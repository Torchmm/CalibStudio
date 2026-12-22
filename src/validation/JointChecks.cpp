#include "JointChecks.hpp"
#include "LcChecks.hpp"
#include "core/CalibrationService.hpp"
namespace studio::lvi {
using rig::require;
namespace {
J difference(const J &a, const J &b) {
    auto x = rig::decode(a), y = rig::decode(b);
    return {{"angle_deg", norm(rig::logRotation(x.rot() * y.rot().t())) * 180. / CV_PI},
            {"translation_mm", norm(x.t() - y.t()) * 1000}};
}
void checkGraph(const J &d) {
    require(d.at("joint") == true && d.at("omitted") == "" && d.at("task") == "lvi_solve" &&
                (d.at("kind") == "joint_board" || d.at("kind") == "joint_natural"),
            "raw three-modality solution required");
    auto &g = d.at("graph");
    std::map<int, std::set<string>> coverage;
    std::map<string, int> counts;
    for (auto &row : g.at("blocks")) {
        string role = row.at(0);
        counts[role]++;
        for (int i : row.at(4)) {
            string key = g.at("parameters").at(i);
            if (key.rfind("rotation/", 0) == 0 || key.rfind("position/", 0) == 0)
                coverage[i].insert(role);
        }
    }
    vector<int> shared;
    for (auto &[i, roles] : coverage)
        if (roles.count("laser") && roles.count("camera") && roles.count("accel") && roles.count("gyro"))
            shared.push_back(i);
    require(shared.size() >= 12 && shared == g.at("shared_ids").get<vector<int>>() &&
                shared.size() == g.at("shared_controls"),
            "missing active common controls");
    for (auto &[role, row] : g.at("modalities").items())
        require(counts[role] == row.at("count"), "inconsistent graph counts");
    require(d.at("direct_count").get<int>() > 0 && d.at("visual_fit").at("count").get<int>() > 0,
            "no active camera");
}
std::set<string> images(const J &d) {
    std::set<string> hashes;
    auto &v = d.at("initializer").at("visual");
    auto add = [&](const J &frames) {
        for (auto &f : frames)
            if (f.contains("sha256"))
                hashes.insert(f.at("sha256").get<string>());
    };
    add(v.at("timing").at("frames"));
    if (v.contains("rig"))
        for (auto &m : v.at("rig").at("members"))
            if (m.contains("frames"))
                add(m.at("frames"));
    require(!hashes.empty(), "no camera source fingerprints");
    return hashes;
}
J repeat(const J &d, const J &other) {
    checkGraph(other);
    auto &cfg = d.at("request"), &ref = other.at("request");
    require(d.at("imu_digest") != other.at("imu_digest") &&
                d.at("index_digest") != other.at("index_digest") && d.at("session") != other.at("session") &&
                (!cfg.contains("bag_sha256") || cfg.at("bag_sha256") != ref.value("bag_sha256", "")),
            "recording reused");
    require(!cfg.value("rig_id", "").empty() && cfg.at("rig_id") == ref.at("rig_id") &&
                d.at("reference") == other.at("reference") &&
                cfg.at("camera").at("profile") == ref.at("camera").at("profile"),
            "different installation or reference optics");
    auto observed = images(d);
    for (auto &h : images(other))
        require(!observed.count(h), "camera observations reused");
    J out = {{"T_I_L", difference(d.at("T_I_L"), other.at("T_I_L"))},
             {"session", other.at("session")},
             {"usable", other.at("usable")},
             {"imu_digest", other.at("imu_digest")},
             {"index_digest", other.at("index_digest")},
             {"sha256", digest(other.dump())}};
    auto clock = [&](string id, const J &a, const J &b) -> J {
        auto epochs = cfg.value("clock_epochs", J::object()), others = ref.value("clock_epochs", J::object());
        if (epochs.value(id, "").empty() || epochs.value(id, "") != others.value(id, "") || !a.is_number() ||
            !b.is_number())
            return nullptr;
        return a.get<double>() - b.get<double>();
    };
    out["laser_difference_ms"] = clock("laser", d.at("laser_ms"), other.at("laser_ms"));
    for (auto &[id, c] : d.at("cameras").items()) {
        auto &b = other.at("cameras").at(id);
        out["cameras"][id] = {{"T_I_C", difference(c.at("T_I_C"), b.at("T_I_C"))},
                              {"T_C_L", difference(c.at("T_C_L"), b.at("T_C_L"))},
                              {"both_direct", c.at("direct") == true && b.at("direct") == true},
                              {"difference_ms", clock(id, c.at("delta_ms"), b.at("delta_ms"))}};
    }
    return out;
}
J staticEvidence(const J &d, const J &o, const fs::path &base) {
    auto ext = lc::readCheck(base / fs::u8path(o.at("static_check").get<string>()));
    auto original = lc::load(base / fs::u8path(o.at("static_extraction").get<string>()));
    const auto &cfg = d.at("request"), &req = ext.at("request");
    require(digest(original.dump()) == ext.at("source_digest") && req == original.at("request"),
            "static source mismatch");
    require(!cfg.value("rig_id", "").empty() && req.at("rig_id") == cfg.at("rig_id") &&
                req.at("profile") == cfg.at("camera").at("profile") && !req.value("session", "").empty() &&
                d.at("session") != req.at("session") && req.at("purpose") == "independent_check",
            "independent static capture required");
    auto ids = images(d);
    for (auto &r : original.at("groups"))
        if (r.contains("image_sha256"))
            require(!ids.count(r.at("image_sha256").get<string>()), "shared target image");
    require(!ext.at("holdout_ids").empty() &&
                ext.at("holdout").at("point_plane_mm").at("count").get<int>() > 0,
            "static holdout missing");
    require(!cfg.contains("initial_T_C_L") && !cfg.contains("static_seed") && !cfg.contains("initial_static"),
            "check cannot use static initializer");
    return {{"T_C_L_check", ext.at("T_C_L")},
            {"error", difference(d.at("T_C_L"), ext.at("T_C_L"))},
            {"source_digest", ext.at("source_digest")},
            {"session", req.at("session")},
            {"holdout", ext.at("holdout")},
            {"surface", ext.at("surface")},
            {"assisted", ext.at("assisted")}};
}
J ablations(const J &d, const J &o, const fs::path &base) {
    J out = J::object();
    for (string name : {"camera", "laser", "imu"}) {
        auto r = read(base / fs::u8path(o.at(name).get<string>()));
        auto cfg = r.at("request");
        cfg.erase("omit");
        require(r.at("kind") == "ablation" && r.at("omitted") == name && r.at("joint") == false &&
                    cfg == d.at("request") && d.at("index_digest") == r.at("index_digest") &&
                    d.at("imu_digest") == r.at("imu_digest") && images(d) == images(r),
                "unmatched ablation");
        auto &g = r.at("graph").at("modalities");
        require(r.at("graph").at("shared_controls") == 0, "active joint graph in ablation");
        for (string role : {"gyro", "accel", "laser", "camera"}) {
            bool removed = role == name || (name == "imu" && (role == "gyro" || role == "accel"));
            require(g.contains(role) != removed, "incorrect ablation graph");
        }
        out[name] = {{"sha256", digest(r.dump())},
                     {"kind", "ablation_after_initialization"},
                     {"modalities", g},
                     {"T_I_C_change", difference(d.at("T_I_C"), r.at("T_I_C"))},
                     {"T_I_L_change", difference(d.at("T_I_L"), r.at("T_I_L"))},
                     {"camera_ms_change", r.at("camera_ms").get<double>() - d.at("camera_ms").get<double>()},
                     {"laser_ms_change", r.at("laser_ms").get<double>() - d.at("laser_ms").get<double>()},
                     {"camera_rms_px", r.at("visual_holdout").at("rms_px")},
                     {"laser_rms_m", r.at("holdout").at("after_rms_m")}};
    }
    return out;
}
struct Bin {
    double laser = 0, camera = 0;
    int points = 0, corners = 0;
    J scans = J::array(), frames = J::array();
    J row() const {
        return {{"laser_points", points},
                {"camera_points", corners},
                {"scan_ids", scans},
                {"frame_ids", frames},
                {"laser_rms_mm", points ? J(1000 * sqrt(laser / points)) : J(nullptr)},
                {"reference_rms_px", corners ? J(sqrt(camera / corners)) : J(nullptr)}};
    }
};
J bins(const J &d) {
    auto path = restorePath(d);
    std::map<string, Bin> result = {{"still", {}}, {"slow", {}}, {"fast", {}}};
    auto at = [&](Ns t, double ms) -> Bin & {
        auto s = path.at(addNs(t, std::llround(ms * 1e6)));
        require(bool(s), "unsupported held timestamp");
        auto speed = s->omega.norm();
        return result.at(speed < .05 ? "still" : speed < .4 ? "slow" : "fast");
    };
    auto training = d.at("training_ids").get<std::set<string>>();
    for (auto &row : d.at("review").at("frames"))
        if (row.at("held") == true) {
            require(!training.count(row.at("id").get<string>()), "laser holdout leaked");
            auto &p = row.at("plane");
            if (!p.is_object() || !p.at("count").get<int>())
                continue;
            auto &b = at(row.at("stamp_ns"), d.at("laser_ms"));
            b.points += p.at("count").get<int>();
            b.laser += p.at("count").get<int>() * std::pow(p.at("after_rms_m").get<double>(), 2);
            b.scans.push_back(row.at("id"));
        }
    auto train = d.at("visual_fit").at("ids").get<std::set<int>>();
    std::map<int, Ns> times;
    for (auto &f : d.at("initializer").at("visual").at("timing").at("frames"))
        times[f.at("sequence").get<int>()] = f.at("time_ns");
    for (auto &e : d.at("visual_holdout").at("frames")) {
        int id = e.at(0);
        require(!train.count(id), "image holdout leaked");
        auto &b = at(times.at(id), d.at("camera_ms"));
        int count = e.at(1);
        b.corners += count;
        b.camera += count * std::pow(e.at(2).get<double>(), 2);
        b.frames.push_back(id);
    }
    J out;
    for (auto &[key, b] : result)
        out[key] = b.row();
    return out;
}
} // namespace
J assess(const J &run, const J &o, const fs::path &base, Job &job) {
    auto &d = session(run, o.value("segment", 0));
    checkGraph(d);
    job.check();
    auto &cfg = d.at("request");
    J blockers = J::array();
    if ((!cfg.contains("source") || cfg.at("source") != "real") || cfg.value("rig_id", "").empty())
        blockers.push_back("numerical_or_undeclared");
    if (!d.contains("observability") || d.at("usable") != true || run.at("usable") != true)
        blockers.push_back("review_solution");
    J out = {{"task", "joint_check"},
             {"schema_version", 2},
             {"session", d.at("session")},
             {"verified", false},
             {"deployable", false},
             {"kind", d.at("kind")},
             {"modalities", d.at("graph").at("modalities")},
             {"shared_controls", d.at("graph").at("shared_controls")},
             {"cameras", d.at("cameras")},
             {"direct_count", d.at("direct_count")},
             {"T_I_L", d.at("T_I_L")},
             {"T_C_L", d.at("T_C_L")},
             {"laser_ms", d.at("laser_ms")},
             {"speed_bins", bins(d)},
             {"angular_breaks_rad_s", {.05, .4}},
             {"static", nullptr},
             {"repeat", nullptr},
             {"ablations", nullptr},
             {"projections", J::array()}};
    int valid = 0;
    for (auto &row : out.at("speed_bins"))
        if (row.at("laser_points") > 0 && row.at("camera_points") > 0)
            valid++;
    if (valid < 2)
        blockers.push_back("limited_speed_support");
    if (o.contains("static_check")) {
        out["static"] = staticEvidence(d, o, base);
        auto &s = out.at("static");
        if (!s.at("surface").at("thickness_mm").is_number() || s.at("surface").at("inconsistent") == true ||
            !s.at("holdout").at("outline_px").at("rms").is_number())
            blockers.push_back("incomplete_static");
    } else
        blockers.push_back("missing_static");
    if (o.contains("repeat")) {
        out["repeat"] = repeat(d, read(base / fs::u8path(o.at("repeat").get<string>())));
        if (out.at("repeat").at("usable") != true)
            blockers.push_back("weak_repeat");
    } else
        blockers.push_back("missing_repeat");
    if (o.contains("ablations"))
        out["ablations"] = ablations(d, o.at("ablations"), base);
    else
        blockers.push_back("missing_ablations");
    out["blockers"] = blockers;
    return out;
}
} // namespace studio::lvi
