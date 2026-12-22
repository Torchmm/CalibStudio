#include "FeatureTracks.hpp"
#include "core/CalibrationService.hpp"
#include "vi/ViState.hpp"
namespace studio::lvi {
using rig::require;
bool triangulate(const vector<Ray> &r, V &point, double &angle) {
    if (r.size() < 5)
        return false;
    R a = R::zeros();
    V b{};
    double baseline = 0;
    angle = 0;
    for (auto &x : r) {
        auto d = x.direction;
        auto plane = R::eye() - d * d.t();
        a += plane;
        b += plane * x.center;
        baseline = std::max(baseline, norm(x.center - r.front().center));
        angle = std::max(angle, std::acos(std::clamp(d.dot(r.front().direction), -1., 1.)));
    }
    if (baseline < .035 || angle < CV_PI / 90)
        return false;
    V eigen;
    cv::eigen(a, eigen);
    if (eigen[2] < eigen[0] * .0001 || !cv::solve(a, b, point, cv::DECOMP_SVD))
        return false;
    vector<double> angular;
    for (auto &x : r) {
        auto dir = point - x.center;
        double depth = dir.dot(x.direction);
        if (depth < .18 || depth > 100)
            return false;
        angular.push_back(norm(dir.cross(x.direction)) / depth);
    }
    return rig::quantile(angular, .5) < .018 && rig::quantile(angular, .9) < .035;
}
J naturalSeed(const J &cfg, const fs::path &base, Job &job) {
    auto &spec = cfg.at("camera");
    auto k = loadCamera(spec.at("profile"));
    auto liSeed = li::seed(cfg, base, job);
    require(liSeed.at("usable") == true, "insufficient metric motion: " + liSeed.value("reason", ""));
    auto il = rig::decode(liSeed.at("T_I_L"));
    require(cfg.contains("initial_T_I_C") != cfg.contains("initial_T_C_L"),
            "natural mode requires one approximate mount");
    auto ic = cfg.contains("initial_T_I_C")
                  ? rig::decode(cfg.at("initial_T_I_C"))
                  : rig::compose(il, rig::inverse(rig::decode(cfg.at("initial_T_C_L"))));
    double cameraMs = cfg.value("initial_camera_ms", 0.);
    require(std::abs(cameraMs) < 2000, "invalid initial camera time");
    Ns dl = std::llround(liSeed.at("delta_ms").get<double>() * 1.e6), dc = std::llround(cameraMs * 1.e6);
    auto path = li::curveFromSeed(liSeed, il, dl, cfg.value("step_ms", 40));
    auto &laser = liSeed.at("trajectory");
    Ns start = addNs(laser.front().at("stamp_ns"), dl - dc),
       end = addNs(laser.back().at("stamp_ns"), dl - dc);
    auto tracked = trackImages(spec, base, start, end, job);
    auto &frames = tracked.frames;
    vector<Pose> poses;
    for (auto &f : frames) {
        auto at = path.at(addNs(f.at("time_ns"), dc));
        require(bool(at), "camera outside motion support");
        auto r = trajectory::logSO3(at->q);
        poses.push_back(rig::compose(Pose({r.x(), r.y(), r.z()}, {at->p.x(), at->p.y(), at->p.z()}), ic));
    }
    struct Candidate {
        int key;
        V point;
        double angle;
    };
    vector<Candidate> valid;
    int shortTracks = 0, weak = 0, inconsistent = 0;
    for (auto &[id, list] : tracked.observations) {
        vector<Ray> rays;
        for (auto &s : list)
            if (!s.held) {
                auto &pose = poses.at(s.sequence);
                rays.push_back({pose.t(), pose.rot() * s.ray});
            }
        if (rays.size() < 5) {
            shortTracks++;
            continue;
        }
        V x;
        double angle;
        if (!triangulate(rays, x, angle)) {
            weak++;
            continue;
        }
        vector<double> residuals;
        for (auto &s : list)
            if (!s.held) {
                auto &p = poses.at(s.sequence);
                P u;
                if (!k.project(p.rot().t() * (x - p.t()), u)) {
                    residuals.clear();
                    break;
                }
                residuals.push_back(norm(s.px - u));
            }
        if (residuals.empty() ||
            *std::max_element(residuals.begin(), residuals.end()) > spec.value("initial_gate_px", 14.)) {
            inconsistent++;
            continue;
        }
        valid.push_back({id, x, angle});
    }
    require(valid.size() >= 32, "insufficient multi-view parallax or inaccurate camera seed");
    J landmarks = J::array();
    // Use a deterministic spread of track births, including late observations.
    size_t limit = std::min<size_t>(valid.size(), std::clamp(spec.value("max_tracks", 220), 32, 1500));
    for (size_t i = 0; i < limit; i++) {
        auto &candidate = valid[i * valid.size() / limit];
        auto x = candidate.point;
        int id = candidate.key;
        landmarks.push_back(
            {{"id", id}, {"xyz", {x[0], x[1], x[2]}}, {"parallax_deg", candidate.angle * 180 / CV_PI}});
        for (auto &s : tracked.observations.at(id))
            frames.at(s.sequence)["observations"].push_back({id, x[0], x[1], x[2], s.px.x, s.px.y});
    }
    J train = J::array(), held = J::array();
    for (auto &f : frames)
        if (f.at("observations").size() >= 6)
            (f.at("held") == true ? held : train).push_back(f.at("sequence"));
    require(train.size() >= 32 && held.size() >= 2, "insufficient tracked frame support");
    J a = {{"scale", 1.},
           {"source", "metric_laser_imu"},
           {"camera_ids", train},
           {"held_camera_ids", held},
           {"first_ns", addNs(start, dc)},
           {"last_ns", addNs(end, dc)}};
    J visual = {{"request", cfg},
                {"timing", {{"frames", std::move(frames)}, {"sha256", liSeed.at("imu_digest")}}}};
    J quality = {
        {"total", tracked.observations.size()}, {"short", shortTracks},     {"weak_depth_or_parallax", weak},
        {"inconsistent", inconsistent},         {"accepted", valid.size()}, {"selected", limit}};
    return {{"task", "lvi_seed"},
            {"kind", "aligned_seed"},
            {"world", "laser_odometry"},
            {"session", cfg.at("session")},
            {"joint", false},
            {"verified", false},
            {"schema_version", 2},
            {"T_I_C", rig::matrix(ic)},
            {"T_I_L", rig::matrix(il)},
            {"T_C_L", rig::matrix(rig::compose(rig::inverse(ic), il))},
            {"laser_ms", liSeed.at("delta_ms")},
            {"camera_ms", cameraMs},
            {"profile_digest", digest(spec.at("profile").dump())},
            {"alignment", a},
            {"time_reference", "imu"},
            {"landmarks", std::move(landmarks)},
            {"track_quality", quality},
            {"visual", std::move(visual)},
            {"laser", std::move(liSeed)}};
}
} // namespace studio::lvi
