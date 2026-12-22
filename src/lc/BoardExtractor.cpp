#include "BoardExtractor.hpp"
#include "core/CalibrationService.hpp"
#include "rig/TargetPose.hpp"
#include "rig/RigGeometry.hpp"
#include "target/TargetRegistry.hpp"
#include "io/PublishDirectory.hpp"
#include <unordered_map>
namespace studio::lc {
using namespace mono;
namespace {
using Ids = vector<int>;
J xyz(V v) {
    return {v[0], v[1], v[2]};
}
using Cell = std::array<int, 3>;
struct Hash {
    size_t operator()(const Cell &x) const {
        return size_t(x[0]) * 73856093u ^ size_t(x[1]) * 19349663u ^ size_t(x[2]) * 83492791u;
    }
};
// Connected occupied voxels, with a second pass after fitting to separate coplanar fragments.
vector<Ids> clusters(const ScanInput &s, const Ids &ids, double cell, int minimum) {
    std::unordered_map<Cell, Ids, Hash> map;
    for (auto i : ids) {
        auto v = s.points[i].xyz;
        map[{int(floor(v[0] / cell)), int(floor(v[1] / cell)), int(floor(v[2] / cell))}].push_back(i);
    }
    vector<Ids> result;
    while (!map.empty()) {
        vector<Cell> pending = {map.begin()->first};
        Ids group;
        while (!pending.empty()) {
            auto k = pending.back();
            pending.pop_back();
            auto it = map.find(k);
            if (it == map.end())
                continue;
            group.insert(group.end(), it->second.begin(), it->second.end());
            map.erase(it);
            for (int a = -1; a <= 1; a++)
                for (int b = -1; b <= 1; b++)
                    for (int c = -1; c <= 1; c++) {
                        Cell key{k[0] + a, k[1] + b, k[2] + c};
                        if (map.count(key))
                            pending.push_back(key);
                    }
        }
        if (group.size() >= size_t(minimum)) {
            std::sort(group.begin(), group.end());
            result.push_back(std::move(group));
        }
    }
    std::sort(result.begin(), result.end(), [](auto &a, auto &b) {
        return a.size() != b.size() ? a.size() > b.size() : a.front() < b.front();
    });
    return result;
}
struct Plane {
    V n;
    double d;
};
Plane fit(const ScanInput &s, const Ids &ids) {
    V center{};
    for (int i : ids)
        center += s.points[i].xyz;
    center /= double(ids.size());
    R scatter = R::zeros();
    for (int i : ids) {
        auto x = s.points[i].xyz - center;
        scatter += x * x.t();
    }
    R vectors;
    V values;
    cv::eigen(scatter, values, vectors);
    V n(vectors(2, 0), vectors(2, 1), vectors(2, 2));
    if (n.dot(center) > 0)
        n = -n;
    return {n, -n.dot(center)};
}
Ids consensus(const ScanInput &s, const Ids &group, double tol, Job &job) {
    cv::RNG rng(1 + group.front());
    int best = 0;
    Plane winner{};
    int stride = std::max(1, int(group.size() / 1800));
    auto pick = [&]() { return s.points[group[rng.uniform(0, int(group.size()))]].xyz; };
    for (int i = 0; i < 180; i++) {
        if (i % 32 == 0)
            job.check();
        auto a = pick(), b = pick(), c = pick();
        auto n = (a - b).cross(a - c);
        if (norm(n) < 1.e-6)
            continue;
        n /= norm(n);
        int count = 0;
        for (size_t j = 0; j < group.size(); j += stride)
            count += std::abs(n.dot(s.points[group[j]].xyz - a)) <= tol;
        if (count > best) {
            winner = {n, -n.dot(a)};
            best = count;
        }
        if (best * stride > group.size() * .95 && i >= 12)
            break;
    }
    if (best < 3)
        return {};
    Ids in;
    for (int pass = 0; pass < 4; pass++) {
        in.clear();
        for (int i : group)
            if (std::abs(winner.n.dot(s.points[i].xyz) + winner.d) <= tol)
                in.push_back(i);
        if (in.size() < 3)
            return {};
        winner = fit(s, in);
    }
    return in;
}
J measure(const ScanInput &s, const Ids &ids, cv::Size2d expected, double distance, double tol,
          double margin) {
    auto plane = fit(s, ids);
    auto n = plane.n;
    auto x = cv::normalize(n.cross(std::abs(n[0]) < .85 ? V(1, 0, 0) : V(0, 1, 0)));
    auto y = n.cross(x);
    vector<cv::Point2f> projected;
    double ss = 0;
    for (int i : ids) {
        auto p = s.points[i].xyz;
        projected.emplace_back(x.dot(p), y.dot(p));
        double err = n.dot(p) + plane.d;
        ss += err * err;
    }
    auto box = cv::minAreaRect(projected);
    V center = box.center.x * x + box.center.y * y - plane.d * n;
    double rms = std::sqrt(ss / ids.size());
    double w = std::max(box.size.width, box.size.height), h = std::min(box.size.width, box.size.height);
    double dw = std::abs(w / std::max(expected.width, expected.height) - 1.);
    double dh = std::abs(h / std::min(expected.width, expected.height) - 1.);
    auto extent = std::abs(norm(center) - distance);
    double coverage = 0, occupied = 0, dispersion = 0;
    if (h > 1.e-5) {
        vector<cv::Point2f> hull;
        cv::convexHull(projected, hull);
        coverage = cv::contourArea(hull) / (w * h);
        // A wall remnant or a narrow frame may have a rectangular hull but an empty interior.
        int grid = std::clamp(int(sqrt(ids.size() / 5.)), 3, 8);
        vector<double> bins(grid * grid);
        auto angle = box.angle * CV_PI / 180.;
        auto bin = [&](double v) { return std::clamp(int((v + .5) * grid), 0, grid - 1); };
        for (auto q : projected) {
            auto v = q - box.center;
            int i = bin((v.x * cos(angle) + v.y * sin(angle)) / box.size.width);
            int j = bin((-v.x * sin(angle) + v.y * cos(angle)) / box.size.height);
            bins[i + j * grid]++;
        }
        for (double b : bins) {
            occupied += double(b > 0) / bins.size();
            double d = b * bins.size() / ids.size() - 1.;
            dispersion += d * d / bins.size();
        }
        dispersion = sqrt(dispersion);
    }
    string reason;
    if (dw > .24 || dh > .24)
        reason = "size_mismatch";
    else if (coverage < .65)
        reason = "incomplete_outline";
    else if (occupied < .82 || dispersion > 1.05)
        reason = "uneven_returns";
    else if (rms > tol * .8)
        reason = "nonplanar";
    else if (extent > margin)
        reason = "distance_mismatch";
    double score = dw + dh + .25 * (1 - coverage) + .15 * rms / tol + .2 * extent / margin;
    return {{"normal", xyz(n)},         {"d", plane.d},         {"center", xyz(center)},
            {"extent_m", {w, h}},       {"rms_m", rms},         {"score", score},
            {"reason", reason},         {"coverage", coverage}, {"occupancy", occupied},
            {"density_cv", dispersion}, {"points", ids.size()}};
}
} // namespace
J planes(const ScanInput &s, cv::Size2d expected, double distance, const J &o, Job &job) {
    double tol = o.value("tolerance_m", .025), cell = o.value("cluster_m", .07),
           margin = o.value("mount_bound_m", 1.);
    int min = o.value("min_points", 40);
    rig::require(tol > 0 && tol < .3 && cell >= .005 && cell <= 1 && margin > 0 && min >= 8 &&
                     expected.area() > 0 && distance > 0,
                 "invalid target extraction settings");
    Ids ids;
    bool assisted = o.contains("roi") || o.contains("candidate");
    auto roi = o.value("roi", vector<double>{-1.e4, -1.e4, -1.e4, 1.e4, 1.e4, 1.e4});
    rig::require(roi.size() == 6 && roi[0] < roi[3] && roi[1] < roi[4] && roi[2] < roi[5],
                 "expected xmin ymin zmin xmax ymax zmax");
    for (size_t i = 0; i < s.points.size(); i++) {
        auto &p = s.points[i].xyz;
        auto range = norm(p);
        if (!(range > .05 && range < 1.e4) ||
            std::abs(range - distance) > margin + .5 * std::hypot(expected.width, expected.height))
            continue;
        if (p[0] >= roi[0] && p[1] >= roi[1] && p[2] >= roi[2] && p[0] <= roi[3] && p[1] <= roi[4] &&
            p[2] <= roi[5])
            ids.push_back(int(i));
    }
    J candidates = J::array(), failed = J::object();
    auto parts = clusters(s, ids, cell, min);
    for (auto &group : parts) {
        job.check();
        auto initial = group.size();
        for (int it = 0; it < 6 && group.size() >= size_t(min); it++) {
            auto in = consensus(s, group, tol, job);
            if (in.size() < size_t(min))
                break;
            for (auto &piece : clusters(s, in, cell, min)) {
                auto c = measure(s, piece, expected, distance, tol, margin);
                string why = c.at("reason");
                if (!why.empty()) {
                    failed[why] = failed.value(why, 0) + 1;
                    continue;
                }
                c["inlier_rows"] = piece;
                c["cluster_points"] = initial;
                candidates.push_back(std::move(c));
            }
            Ids left;
            std::set_difference(group.begin(), group.end(), in.begin(), in.end(), std::back_inserter(left));
            group.swap(left);
        }
    }
    std::sort(candidates.begin(), candidates.end(),
              [](auto &a, auto &b) { return a.at("score") < b.at("score"); });
    J choice = nullptr;
    string reason;
    if (ids.size() < size_t(min))
        reason = "sparse_roi";
    else if (candidates.empty())
        reason = "no_size_consistent_plane";
    else if (o.contains("candidate")) {
        size_t i = o.at("candidate");
        rig::require(i < candidates.size(), "invalid candidate");
        choice = i;
    } else if (candidates.size() > 1 &&
               candidates[1]["score"].get<double>() - candidates[0]["score"].get<double>() < .07)
        reason = "ambiguous_planes";
    else
        choice = 0;
    return {{"selected", choice},    {"reason", reason},
            {"assisted", assisted},  {"input", s.points.size()},
            {"cropped", ids.size()}, {"clusters", parts.size()},
            {"rejections", failed},  {"candidates", std::move(candidates)}};
}
J extract(const J &config, const fs::path &base, Job &job) {
    auto target = Target::parse(config.at("target"));
    rig::require(target.coded() || target.kind == "checkerboard",
                 "use a coded target or rectangular checkerboard");
    auto profile = config.at("profile");
    auto k = loadCamera(profile);
    auto extent = target.extent();
    extent.width *= .001 * target.scale();
    extent.height *= .001 * target.scale();
    auto options = config.value("extraction", J::object());
    J groups = J::array();
    int valid = 0;
    std::set<string> names, images, clouds;
    for (auto &item : config.at("groups")) {
        string id = item.at("id"), split = item.at("split");
        rig::require(item.at("static") == true && !id.empty() && names.insert(id).second &&
                         (split == "fit" || split == "holdout"),
                     "unique static group and explicit split required");
        job.check("提取平面 " + id);
        auto path = base / fs::u8path(item.at("image").get<string>());
        auto cloud = base / fs::u8path(item.at("cloud").get<string>());
        auto img = image(path);
        int w = profile.at("image_size")[0], h = profile.at("image_size")[1];
        rig::require(img.size() == cv::Size(w, h) && !img.empty(), "missing or mismatched image");
        string ih = digest(bytes(path)), ch = digest(bytes(cloud));
        rig::require(images.insert(ih).second && clouds.insert(ch).second, "duplicate exposure or scan");
        J row = {{"id", id},
                 {"split", split},
                 {"image_sha256", ih},
                 {"cloud_sha256", ch},
                 {"image", item.at("image")},
                 {"cloud", item.at("cloud")},
                 {"reason", ""}};
        auto obs = detectTarget(target, img, true).data;
        View v;
        for (auto &p : obs.at("points")) {
            auto &x = p.at("xyz_m"), &u = p.at("uv");
            v.x.emplace_back(x[0], x[1], 0.);
            v.p.emplace_back(u[0], u[1]);
            v.ids.push_back(p.at("id"));
        }
        auto fits = estimateBoardPose(k, w, h, v, job);
        if (fits.empty() || fits[0].rms > options.value("max_rms_px", 2.) ||
            (fits.size() > 1 && fits[1].rms - fits[0].rms < .01)) {
            row["detection_reason"] = obs.at("reason");
            row["reason"] = fits.empty()                                         ? "missing_board"
                            : fits.front().rms > options.value("max_rms_px", 2.) ? "poor_board_pose"
                                                                                 : "ambiguous_board_pose";
            groups.push_back(std::move(row));
            continue;
        }
        auto pose = fits.front().pose;
        auto r = pose.rot();
        V center = r * V(.5 * extent.width - .001 * target.border * target.scale(),
                         .5 * extent.height - .001 * target.border * target.scale(), 0.) +
                   pose.t();
        V n = r * V(0, 0, 1);
        if (n.dot(center) > 0)
            n = -n;
        row["camera"] = {{"normal", xyz(n)},           {"d", -n.dot(center)},
                         {"center", xyz(center)},      {"T_C_B", rig::matrix(pose)},
                         {"rms_px", fits.front().rms}, {"coded", target.coded()},
                         {"corners", obs.at("points")}};
        auto opts = options;
        if (item.contains("roi"))
            opts["roi"] = item.at("roi");
        if (item.contains("candidate"))
            opts["candidate"] = item.at("candidate");
        J spec = item.value("reader", J{{"format", "pcd"}});
        spec["id"] = id;
        decodeCloud(spec, cloud, job, [&](ScanInput &&scan) {
            rig::require(!row.contains("lidar"), "one scan per static exposure required");
            auto p = planes(scan, extent, norm(center), opts, job);
            if (p.at("selected").is_number()) {
                auto &c = p["candidates"].at(p["selected"].get<size_t>());
                J pts = J::array();
                for (auto &i : c.at("inlier_rows"))
                    pts.push_back(xyz(scan.points.at(i.get<size_t>()).xyz));
                row["inliers"] = std::move(pts);
                valid++;
            } else
                row["reason"] = p.at("reason");
            row["lidar"] = std::move(p);
        });
        rig::require(row.contains("lidar"), "empty point source");
        groups.push_back(std::move(row));
    }
    return {{"schema_version", 2},
            {"task", "lc_extract"},
            {"input_root", fs::absolute(base.empty() ? fs::path(".") : base).lexically_normal().u8string()},
            {"request", config},
            {"extent_m", {extent.width, extent.height}},
            {"groups", std::move(groups)},
            {"valid", valid}};
}
void save(const J &doc, const fs::path &dest, Job &job) {
    rig::require(!dest.filename().empty() && !fs::exists(dest), "new lc directory required");
    auto tmp = dest;
    tmp += ".tmp-" + std::to_string(cv::getTickCount());
    rig::require(fs::create_directories(tmp), "cannot stage planes");
    try {
        auto raw = doc.dump();
        writeFile(tmp / "lc.json", raw);
        writeFile(tmp / "lc.sha256", digest(raw));
        rig::require(load(tmp) == doc, "lc readback mismatch");
        publishDirectory(tmp, dest, job);
    } catch (...) {
        std::error_code ec;
        fs::remove_all(tmp, ec);
        throw;
    }
}
J load(const fs::path &src) {
    auto raw = bytes(src / "lc.json");
    rig::require(digest(raw) == bytes(src / "lc.sha256"), "lc digest mismatch");
    return J::parse(raw);
}
} // namespace studio::lc
