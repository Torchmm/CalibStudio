#include "ScanOdometry.hpp"
#include "vi/ViState.hpp"
#include "time/Diagnostics.hpp"
#include "core/CalibrationService.hpp"
#include "io/PublishDirectory.hpp"
namespace studio::li {
using rig::require;
vector<Scan> readScans(const J &config, const fs::path &base, Job &job, double cell) {
    auto dir = base / fs::u8path(config.at("cloud").get<string>());
    auto cloud = openCloud(dir);
    auto &scans = cloud.at("scans");
    require(scans.size() >= 2, "need at least two raw scans");
    vector<Scan> result;
    for (size_t i = 0; i < scans.size(); i++) {
        auto &s = scans[i];
        string id = s.at("id");
        job.check("读取扫描 " + id);
        require(s.at("dynamic_eligible") == true && s.at("state") == "raw",
                id + ": ineligible point times " + s.at("blocked_by").dump());
        Ns a = s.at("first_ns"), b = s.at("last_ns"), duration = s.at("duration_ns");
        require(duration > 0 && duration <= 500000000 && subtractNs(b, a) > .20 * duration,
                "check point time units and duration");
        Ns mid = addNs(a, subtractNs(b, a) / 2);
        Scan scan{id, mid, {}};
        for (size_t j = 0; j < s.at("blocks").size(); j++) {
            auto v = cloudBlock(dir, cloud, i, j, job);
            scan.points.insert(scan.points.end(), v.begin(), v.end());
        }
        if (cell > 0)
            scan.points = thin(scan.points, cell);
        require(!scan.points.empty(), id + ": no usable returns");
        result.push_back(std::move(scan));
    }
    return result;
}
J seed(const J &cfg, const fs::path &base, Job &job) {
    auto data = analyzeChannels(cfg, base, job);
    require(data.streams.size() == 1 && data.streams.front().acceleration && !data.streams.front().paired,
            "one six-axis sensor required");
    auto &imu = data.streams.front();
    auto raw = readScans(cfg, base, job);
    auto withheld = cfg.value("holdout_ids", std::set<string>{});
    vector<Scan> scans;
    vector<size_t> original;
    for (size_t i = 0; i < raw.size(); i++) {
        if (withheld.erase(raw[i].id))
            continue;
        original.push_back(i);
        scans.push_back(std::move(raw[i]));
    }
    require(withheld.empty() && scans.size() >= 2, "missing holdout scan or insufficient input");
    auto dir = base / fs::u8path(cfg.at("cloud").get<string>());
    J r = {{"task", "li_seed"},
           {"schema_version", 2},
           {"request", cfg},
           {"index_digest", bytes(dir / "cloud.sha256")},
           {"imu_digest", imu.info.at("sha256")},
           {"usable", false},
           {"T_I_L", nullptr},
           {"delta_ms", nullptr},
           {"registration", J::array()},
           {"direction", "t_imu=t_lidar+delta"},
           {"verified", false}};
    auto fail = [&](string why) {
        r["reason"] = why;
        return r;
    };
    size_t best = 0, start = 0, count = 1;
    vector<Pose> odom(scans.size());
    Pose previous;
    for (size_t i = 1; i < scans.size(); i++) {
        job.check("帧间配准 " + scans[i].id);
        // Last six successful sweeps, expressed in the previous scan. Never cross a failed link.
        auto target = scans[i - 1];
        auto inv = rig::inverse(odom[i - 1]);
        size_t begin = std::max(start, i >= 6 ? i - 6 : 0);
        for (size_t j = begin; j + 1 < i; j++) {
            auto T = rig::compose(inv, odom[j]);
            auto rot = T.rot();
            auto t = T.t();
            for (auto p : scans[j].points) {
                p.xyz = rot * p.xyz + t;
                target.points.push_back(p);
            }
        }
        auto match = registerScans(target, scans[i], previous, job);
        if (!match.ok && start + 1 < i) {
            auto fallback = registerScans(target, scans[i], {}, job);
            fallback.data["first_attempt"] = match.data;
            match = std::move(fallback);
        }
        match.data["map_begin"] = original.at(begin);
        r["registration"].push_back(std::move(match.data));
        if (match.ok) {
            previous = match.pose;
            odom[i] = rig::compose(odom[i - 1], match.pose);
            if (i - start + 1 > count) {
                best = start;
                count = i - start + 1;
            }
        } else {
            start = i;
            previous = {};
        }
    }
    VisualMotion motion;
    vi::Frames frames;
    J poses = J::array();
    // The viewing pattern of a non-repetitive scanner changes inside a 100 ms cycle.
    // Compare integrated gyro over a longer interval to suppress scan-to-scan jitter.
    int window = cfg.value("angular_interval_ms", cfg.value("scan_pattern", "") == "nonrepetitive" ? 100 : 0);
    require(window >= 0 && window <= 500, "invalid angular interval");
    auto stride = std::max<size_t>(
        1, size_t(std::llround(window * .001 / secondsSince(scans[1].stamp, scans[0].stamp))));
    r["angular_stride"] = stride;
    for (auto i = best; i < best + count; i++) {
        auto &x = odom[i];
        auto time = scans[i].stamp;
        poses.push_back(
            {{"index", original.at(i)}, {"id", scans[i].id}, {"stamp_ns", time}, {"T_W_L", rig::matrix(x)}});
        frames.push_back({int(i), time, trajectory::expSO3(trajectory::Vec3(x.a[0], x.a[1], x.a[2])),
                          vi::vector3(x.t()), nullptr});
        if (i < best + stride)
            continue;
        auto last = scans[i - stride].stamp;
        motion.rates.push_back(
            {last, time, rig::logRotation(odom[i - stride].rot().t() * x.rot()) / secondsSince(time, last)});
    }
    r["trajectory"] = std::move(poses);
    r["longest_segment"] = count;
    if (count < 60)
        return fail("insufficient_contiguous_registration");
    try {
        auto lag = searchLag(imu, motion, cfg.value("lag", J::object()), job);
        auto init = vi::align(lag, imu, job);
        lag["mode"] = "lidar_magnitude";
        lag["direction"] = r["direction"];
        for (auto &row : lag["series"]) {
            row["lidar"] = row.at("visual");
            row.erase("visual");
        }
        r["timing"] = std::move(lag);
        init["R_I_L"] = init.at("R_I_C");
        init.erase("R_I_C");
        init["direction"] = r["direction"];
        init["task"] = "lidar_hand_eye";
        if (init.at("reason") == "motion_inconsistent_check_fixed_board")
            init["reason"] = "motion_inconsistent_check_registration";
        r["rotation"] = init;
        if (!init.at("usable").get<bool>())
            return fail(init.at("reason"));
        vi::Installation s;
        s.shift = init.at("delta_ms").get<double>() * .001;
        auto &rot = init.at("R_I_L");
        vi::Mat R;
        for (int i = 0; i < 3; i++)
            for (int j = 0; j < 3; j++)
                R(i, j) = rot[i][j];
        s.ic = trajectory::Quatd(R);
        auto lastFit = r["timing"]["series"].get<vector<J>>();
        Ns end = frames.front().time;
        for (auto &sample : lastFit)
            if (sample.at("split") == "fit")
                end = sample.at("end_ns");
        while (!frames.empty() && frames.back().time > end)
            frames.pop_back();
        if (frames.size() < 18)
            return fail("short_acceleration_window");
        r["translation"] = vi::initialize(s, frames, imu, cfg.value("gravity_m_s2", 9.80665));
        if (s.lever.norm() > cfg.value("max_lever_m", 3.) || s.ba.norm() > 3.)
            return fail("implausible_lever_or_bias");
        auto q = trajectory::logSO3(s.ic);
        Pose pose({q.x(), q.y(), q.z()}, {s.lever.x(), s.lever.y(), s.lever.z()});
        r["T_I_L"] = rig::matrix(pose);
        r["delta_ms"] = init.at("delta_ms");
        r["usable"] = true;
        r["reason"] = "";
        return r;
    } catch (const std::invalid_argument &e) {
        return fail(e.what());
    }
}
namespace {
void exportTables(J &r, const fs::path &tmp, Job &job) {
    auto save = [&](const string &name, const string &body) {
        writeFile(tmp / name, body);
        require(bytes(tmp / name) == body, "LI table readback mismatch");
        r["files"][name] = digest(body);
    };
    auto append = [](string &body, const J &values) {
        for (auto &v : values)
            body += "," + v.dump();
    };
    auto &trajectory = r.at("trajectory");
    string knots = "control,time_ns,px,py,pz,qx,qy,qz,qw,fixed_padding\n";
    auto fixed = r.at("fixed_padding_controls").get<std::set<int>>();
    int index = 0;
    for (auto &k : trajectory.at("knots")) {
        Ns stamp = addNs(trajectory.at("start_ns"), trajectory.at("step_ns").get<Ns>() * (index - 1));
        knots += std::to_string(index) + "," + std::to_string(stamp);
        append(knots, k.at("p"));
        append(knots, k.at("xyzw"));
        knots += fixed.count(index++) ? ",1\n" : ",0\n";
    }
    save("trajectory.csv", knots);
    string bias = "time_ns,gx,gy,gz,ax,ay,az\n";
    for (auto &b : r.at("bias")) {
        bias += b.at("stamp_ns").dump();
        append(bias, b.at("gyro_rad_s"));
        append(bias, b.at("accel_m_s2"));
        bias += "\n";
    }
    save("bias.csv", bias);
    string points = "scan,point,time_ns,ring,x,y,z,cx,cy,cz\n";
    index = 0;
    for (auto &s : r.at("review").at("frames")) {
        job.check();
        for (auto &p : s.at("points")) {
            points += std::to_string(index) + "," + p[0].dump() + "," +
                      std::to_string(addNs(s.at("stamp_ns"), p[1])) + ",";
            if (!p[2].is_null())
                points += p[2].dump();
            append(points, p[3]);
            append(points, p[4]);
            points += "\n";
        }
        ++index;
    }
    save("point_time.csv", points);
}
} // namespace
void publish(const J &result, const fs::path &dest, Job &job) {
    require(!dest.filename().empty() && !fs::exists(dest), "new LI output required");
    auto tmp = dest;
    tmp += ".tmp-" + std::to_string(cv::getTickCount());
    require(fs::create_directories(tmp), "cannot stage LI result");
    try {
        J r = result;
        if (r.value("task", "") == "li_solve")
            exportTables(r, tmp, job);
        auto raw = r.dump();
        writeFile(tmp / "li.json", raw);
        writeFile(tmp / "li.sha256", digest(raw));
        require(J::parse(bytes(tmp / "li.json")) == r, "LI readback mismatch");
        publishDirectory(tmp, dest, job);
    } catch (...) {
        std::error_code ec;
        fs::remove_all(tmp, ec);
        throw;
    }
}
} // namespace studio::li
