#include "MotionProjection.hpp"
#include "vi/ViState.hpp"
#include "lc/Projection.hpp"
#include "io/PublishDirectory.hpp"
#include "core/CalibrationService.hpp"
#include <opencv2/imgcodecs.hpp>
namespace studio::lvi {
using rig::require;
using namespace trajectory;
namespace {
V vec(Vec3 v) {
    return {v[0], v[1], v[2]};
}
Pose pose(const Spline &path, Ns t) {
    auto s = path.at(t);
    require(bool(s), "time outside trajectory");
    return {vec(logSO3(s->q)), vec(s->p)};
}
cv::Mat decode(const string &data, int flags) {
    require(!data.empty(), "missing image");
    auto im = cv::imdecode(cv::Mat(1, int(data.size()), CV_8U, const_cast<char *>(data.data())),
                           flags | cv::IMREAD_IGNORE_ORIENTATION);
    require(!im.empty(), "invalid image");
    return im;
}
vector<CloudPoint> loadScan(const fs::path &root, const J &index, int i, Job &job) {
    vector<CloudPoint> data;
    auto &scan = index.at("scans").at(i);
    require(scan.at("state") == "raw" && scan.at("dynamic_eligible") == true, "raw firing times required");
    for (size_t j = 0; j < scan.at("blocks").size(); j++) {
        auto block = cloudBlock(root, index, i, j, job);
        data.insert(data.end(), block.begin(), block.end());
    }
    return data;
}
using Key = std::array<int, 3>;
using Cells = std::map<Key, vector<V>>;
Key cell(V v) {
    require(norm(v) < 1e6, "invalid motion point");
    return {int(floor(v[0] * 4)), int(floor(v[1] * 4)), int(floor(v[2] * 4))};
}
bool nearby(V v, const Cells &other) {
    auto c = cell(v);
    for (int x = -1; x <= 1; x++)
        for (int y = -1; y <= 1; y++)
            for (int z = -1; z <= 1; z++) {
                auto it = other.find({c[0] + x, c[1] + y, c[2] + z});
                if (it != other.end())
                    for (auto &p : it->second)
                        if (norm(p - v) < .25)
                            return true;
            }
    return false;
}
} // namespace
V projectMotion(const Spline &path, const Pose &il, const Pose &ic, V raw, Ns firing, Ns exposure, Ns dl,
                Ns dc) {
    auto wl = rig::compose(pose(path, addNs(firing, dl)), il);
    auto cw = rig::inverse(rig::compose(pose(path, addNs(exposure, dc)), ic));
    return cw.rot() * (wl.rot() * raw + wl.t()) + cw.t();
}
Spline restorePath(const J &d) {
    auto &s = d.at("trajectory"), &knots = s.at("knots");
    require(knots.size() >= 4 && knots.size() < 1000000, "invalid trajectory length");
    Spline path({s.at("start_ns"), s.at("step_ns"), int(knots.size())});
    for (int i = 0; i < path.grid.controls; i++) {
        auto &v = knots.at(i), &q = v.at("xyzw");
        path.q[i] = Quatd(q.at(3), q.at(0), q.at(1), q.at(2));
        path.p[i] = vi::vector3(v.at("p"));
        require(std::abs(path.q[i].norm() - 1) < 1.e-7 && path.p[i].allFinite(),
                "invalid trajectory controls");
    }
    return path;
}
const J &session(const J &run, int i) {
    require(run.at("task") == "lvi_solve", "joint result required");
    if (run.contains("sessions"))
        return run.at("sessions").at(i);
    require(i == 0, "unknown joint session");
    return run;
}
ProjectionReview project(const J &run, const J &o, const fs::path &base, Job &job) {
    int si = o.value("segment", 0);
    auto &d = session(run, si);
    auto source = base / fs::u8path(o.at("source").get<string>());
    auto cfg = J::parse(bytes(source));
    if (cfg.value("mode", "") == "sessions") {
        source = source.parent_path() / fs::u8path(cfg.at("sessions").at(si).at("config").get<string>());
        cfg = J::parse(bytes(source));
    }
    require(cfg == d.at("request"), "source config differs from solve");
    auto dir = source.parent_path();
    string ref = d.at("reference"), id = o.value("camera_id", ref);
    auto &channel = d.at("cameras").at(id);
    require(channel.at("direct") == true && channel.at("delta_ms").is_number(), "no direct camera or clock");
    auto &visual = d.at("initializer").at("visual");
    auto camera = &cfg.at("camera");
    auto frames = &visual.at("timing").at("frames");
    if (id != ref) {
        auto &members = cfg.at("rig").at("members");
        for (size_t i = 0; i < members.size(); i++)
            if (members[i].at("id") == id) {
                camera = &members[i].at("camera");
                frames = &visual.at("rig").at("members")[i].at("frames");
            }
    }
    auto &profile = camera->at("profile");
    auto k = loadCamera(profile);
    int sequence = o.at("sequence");
    auto it =
        std::find_if(frames->begin(), frames->end(), [&](auto &v) { return v.at("sequence") == sequence; });
    require(it != frames->end(), "no matching frame");
    auto &f = *it;
    auto file = fs::u8path(f.at("path").get<string>());
    require(file.filename() == file, "invalid source image name");
    auto data = bytes((dir / fs::u8path(camera->at("timing").get<string>())).parent_path() / file);
    require(digest(data) == f.at("sha256"), "camera pixels changed");
    ProjectionReview r;
    r.image = decode(data, cv::IMREAD_COLOR);
    r.overlay = r.image.clone();
    cv::Mat mask;
    if (o.contains("mask"))
        mask = decode(bytes(base / fs::u8path(o.at("mask").get<string>())), cv::IMREAD_GRAYSCALE);
    auto path = restorePath(d);
    auto il = rig::decode(d.at("T_I_L")), ic = rig::decode(channel.at("T_I_C"));
    auto angles = vec(vi::vector3(o.value("rotation_deg", J::array({0., 0., 0.}))));
    auto move = vec(vi::vector3(o.value("translation_mm", J::array({0., 0., 0.}))));
    double addL = o.value("laser_ms_add", 0.), addC = o.value("camera_ms_add", 0.);
    bool manual = norm(angles) > 0 || norm(move) > 0 || addL != 0 || addC != 0;
    require(norm(angles) <= 360 && norm(move) <= 10000 && std::abs(addL) <= 100 && std::abs(addC) <= 100,
            "invalid perturbation");
    il = rig::compose(Pose(angles * (CV_PI / 180), move * .001), il);
    Ns dl = std::llround((d.at("laser_ms").get<double>() + addL) * 1e6);
    Ns dc = std::llround((channel.at("delta_ms").get<double>() + addC) * 1e6);
    Ns exposure = f.at("time_ns"), t = addNs(exposure, dc);
    auto motion = path.at(t);
    require(bool(motion), "exposure outside support");
    auto &ledger = d.at("review").at("frames");
    auto selected = ledger.begin();
    auto gap = [&](auto &v) { return std::abs(secondsSince(addNs(v.at("stamp_ns"), dl), t)); };
    if (o.contains("scan")) {
        selected =
            std::find_if(ledger.begin(), ledger.end(), [&](auto &v) { return v.at("id") == o.at("scan"); });
    } else
        selected =
            std::min_element(ledger.begin(), ledger.end(), [&](auto &a, auto &b) { return gap(a) < gap(b); });
    require(selected != ledger.end() && gap(*selected) <= .25, "no matching scan");
    auto root = dir / fs::u8path(cfg.at("cloud").get<string>());
    auto index = openCloud(root);
    require(bytes(root / "cloud.sha256") == d.at("index_digest"), "laser index changed");
    int i = 0;
    auto &scans = index.at("scans");
    while (i < int(scans.size()) && scans[i].at("id") != selected->at("id"))
        i++;
    require(i < int(scans.size()), "missing scan");
    auto convert = [&](auto &p) {
        require(bool(p.time), "missing firing time");
        return projectMotion(path, il, ic, p.xyz, *p.time, exposure, dl, dc);
    };
    Cells context;
    for (int j : {i - 1, i + 1})
        if (j >= 0 && j < int(scans.size())) {
            for (auto &p : loadScan(root, index, j, job)) {
                if (!p.time || !path.at(addNs(*p.time, dl)))
                    continue;
                auto x = convert(p);
                context[cell(x)].push_back(x);
            }
        }
    auto raw = loadScan(root, index, i, job);
    vector<size_t> keys;
    for (size_t j = 0; j < raw.size(); j++) {
        if (j % 2048 == 0)
            job.check();
        auto x = convert(raw[j]);
        if (!nearby(x, context))
            continue;
        r.points.push_back(x);
        keys.push_back(j);
    }
    auto projection = lc::project(k, r.image.size(), r.points, job, mask);
    auto &stats = projection.stats;
    stats["raw_points"] = raw.size();
    stats["temporally_unsupported"] = raw.size() - keys.size();
    stats["coverage"] = double(projection.visible.size()) / std::max<size_t>(1, raw.size());
    // Compare near-side range discontinuities with image edges. An empty set has no score.
    cv::Mat1f ranges((r.image.rows + 5) / 6, (r.image.cols + 5) / 6, 0.f);
    for (auto &h : projection.visible) {
        auto &entry = ranges(int(h.uv.y / 6), int(h.uv.x / 6));
        if (!entry || entry > h.depth)
            entry = float(h.depth);
    }
    cv::Mat gray, edges, dist;
    cv::cvtColor(r.image, gray, cv::COLOR_BGR2GRAY);
    cv::Canny(gray, edges, 70, 150);
    if (!mask.empty())
        cv::bitwise_and(edges, mask, edges);
    cv::distanceTransform(255 - edges, dist, cv::DIST_L2, cv::DIST_MASK_PRECISE);
    double ss = 0;
    int candidates = 0, n = 0;
    J hits = J::array();
    bool residual = o.value("color", "depth") == "residual";
    std::map<string, std::pair<int, double>> bins;
    for (auto &h : projection.visible) {
        auto &p = raw.at(keys.at(h.index));
        int x = int(h.uv.x), y = int(h.uv.y);
        int gx = x / 6, gy = y / 6;
        bool boundary = false;
        for (auto dxy : {cv::Point(1, 0), cv::Point(-1, 0), cv::Point(0, 1), cv::Point(0, -1)}) {
            int a = gx + dxy.x, b = gy + dxy.y;
            if (a >= 0 && a < ranges.cols && b >= 0 && b < ranges.rows &&
                ranges(b, a) > h.depth + std::max(.25, h.depth * .1))
                boundary = true;
        }
        J error = nullptr;
        double e = dist.at<float>(y, x);
        if (boundary) {
            candidates++;
            if (e <= 10) {
                error = e;
                ss += e * e;
                n++;
                for (string group :
                     {h.depth < 3    ? "near"
                      : h.depth < 10 ? "medium"
                                     : "far",
                      x < r.image.cols / 2 ? "left" : "right", y < r.image.rows / 2 ? "upper" : "lower"}) {
                    auto &bin = bins[group];
                    bin.first++;
                    bin.second += e * e;
                }
            }
        }
        hits.push_back({p.index, *p.time, h.uv.x, h.uv.y, h.depth, error, p.ring ? J(*p.ring) : J(nullptr)});
        double u = std::clamp(h.depth / 12., 0., 1.);
        cv::Scalar ink = residual ? (error.is_null() ? cv::Scalar(139, 145, 157)
                                                     : cv::Scalar(60, 255 - 20 * e, 40 + 21 * e))
                                  : cv::Scalar(50 + 205 * u, 222, 255 - 220 * u);
        cv::circle(r.overlay, {x, y}, 2, ink, -1, cv::LINE_AA);
    }
    J byGroup = J::object();
    for (auto &[name, bin] : bins)
        byGroup[name] = {{"count", bin.first}, {"rms_px", sqrt(bin.second / bin.first)}};
    auto &held = id == ref ? d.at("visual_holdout").at("ids") : channel.at("score_ids");
    bool heldCamera = std::find(held.begin(), held.end(), sequence) != held.end();
    r.data = {{"task", "motion_projection"},
              {"schema_version", 2},
              {"verified", false},
              {"source_joint", d.at("joint")},
              {"session", d.at("session")},
              {"camera_id", id},
              {"sequence", sequence},
              {"manual", manual},
              {"request", o},
              {"exposure_ns", exposure},
              {"exposure_imu_ns", t},
              {"camera_ms", dc * 1e-6},
              {"laser_ms", dl * 1e-6},
              {"image_sha256", f.at("sha256")},
              {"scan", selected->at("id")},
              {"scan_gap_ms", gap(*selected) * 1000},
              {"held_camera", heldCamera},
              {"held_scan", selected->at("held")},
              {"omega_rad_s", vi::xyz(motion->omega)},
              {"speed_m_s", motion->v.norm()},
              {"edge_candidates", candidates},
              {"edge_matches", n},
              {"edge_rms_px", n >= 6 ? J(sqrt(ss / n)) : J(nullptr)},
              {"edge_groups", byGroup},
              {"stats", stats},
              {"hit_fields", {"point", "time_ns", "u", "v", "range_m", "edge_distance_px", "ring"}},
              {"hits", std::move(hits)}};
    return r;
}
void writeProjection(const ProjectionReview &r, const fs::path &dest, Job &job) {
    require(!dest.filename().empty() && !fs::exists(dest), "new projection directory required");
    auto tmp = dest;
    tmp += ".tmp-" + std::to_string(cv::getTickCount());
    require(fs::create_directories(tmp), "cannot stage projection");
    try {
        vector<uchar> encoded;
        require(cv::imencode(".png", r.overlay, encoded), "projection encoding failed");
        auto body = string(encoded.begin(), encoded.end());
        writeFile(tmp / "overlay.png", body);
        J d = r.data;
        d["overlay_sha256"] = digest(body);
        writeFile(tmp / "projection.json", d.dump());
        require(J::parse(bytes(tmp / "projection.json")) == d &&
                    digest(bytes(tmp / "overlay.png")) == d.at("overlay_sha256"),
                "projection readback failed");
        publishDirectory(tmp, dest, job);
    } catch (...) {
        std::error_code ec;
        fs::remove_all(tmp, ec);
        throw;
    }
}
} // namespace studio::lvi
