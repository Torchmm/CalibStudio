#include "ExternalRun.hpp"
#include "core/CalibrationService.hpp"
namespace studio::external {
using namespace mono;
using rig::require;
J read(const fs::path &dir) {
    auto log = J::parse(bytes(dir / "run.json"));
    require(log.at("status") == "external_complete" &&
                log.at("pin") == "7785ce756290b0113cdaa0ce3037d5e3d6bae0d2",
            "incomplete or unsupported iKalibr run");
    auto body = bytes(dir / "external.json");
    require(log.at("sha256") == digest(body), "external result changed");
    auto d = J::parse(body);
    auto plan = J::parse(bytes(dir / "plan.json"));
    require(d.at("task") == "external_ikalibr" && d.at("pin") == log.at("pin") &&
                plan.at("pin") == log.at("pin") &&
                d.at("parameter_sha256") == digest(bytes(dir / "output" / "ikalibr_param.yaml")) &&
                d.at("config_sha256") == digest(bytes(dir / "config.yaml")) &&
                d.at("session") == plan.at("request").at("session") &&
                d.at("bag_sha256") == plan.at("bag_sha256") &&
                d.at("direction") == "t_imu=t_sensor+delta_ms/1000",
            "external run provenance mismatch");
    require(!log.at("steps").empty(), "missing external log");
    for (auto &entry : log.at("steps")) {
        auto file = fs::u8path(entry.at("log").get<string>());
        require(file == file.filename() && file.extension() == ".log" && entry.at("exit") == 0 &&
                    entry.at("sha256") == digest(bytes(dir / file)),
                "external step failed or log changed");
    }
    return d;
}
lvi::ProjectionReview replay(const J &native, const J &candidate, const J &request, const fs::path &base,
                             Job &job) {
    int segment = request.value("segment", 0);
    auto &s = lvi::session(native, segment);
    auto &cfg = s.at("request");
    require(s.at("joint") == true && s.at("session") == candidate.at("session") &&
                cfg.at("bag_sha256") == candidate.at("bag_sha256") &&
                cfg.at("camera").at("profile") == candidate.at("camera_profile"),
            "same bag digest, session and reference optics required");
    string ref = s.at("reference");
    require(request.value("camera_id", ref) == ref, "external comparison requires reference camera");
    for (auto field : {"laser_ms_add", "camera_ms_add", "translation_mm", "rotation_deg"})
        require(!request.contains(field), "manual change not permitted for external replay");
    J local = s, options = request;
    options["segment"] = 0;
    if (native.contains("sessions")) {
        auto file = base / fs::u8path(options.at("source").get<string>());
        auto sessions = J::parse(bytes(file));
        options["source"] =
            (file.parent_path() / fs::u8path(sessions.at("sessions").at(segment).at("config").get<string>()))
                .u8string();
    }
    J errors = J::object();
    for (string id : {"L", "C"}) {
        string key = "T_I_" + id, delay = id == "L" ? "laser_ms" : "camera_ms";
        auto a = rig::decode(s.at(key)), b = rig::decode(candidate.at(key));
        require(std::abs(candidate.at(delay).get<double>()) < 2000., "invalid external time");
        errors[id] = {
            {"angle_deg", norm(rig::logRotation(a.rot() * b.rot().t())) * 180. / CV_PI},
            {"translation_mm", norm(a.t() - b.t()) * 1000.},
            {"native_minus_external_ms", s.at(delay).get<double>() - candidate.at(delay).get<double>()}};
        local[key] = candidate.at(key);
        local[delay] = candidate.at(delay);
    }
    auto &ch = local.at("cameras").at(ref);
    ch["T_I_C"] = candidate.at("T_I_C");
    ch["delta_ms"] = candidate.at("camera_ms");
    local["joint"] = false;
    auto baseline = lvi::project(native, request, base, job);
    options["scan"] = baseline.data.at("scan");
    auto r = lvi::project(local, options, base, job);
    r.data["task"] = "external_ikalibr_replay";
    r.data["request"] = request;
    r.data["external"] = candidate;
    r.data["difference"] = errors;
    r.data["native_edge_rms_px"] = baseline.data.at("edge_rms_px");
    r.data["native_visible"] = baseline.data.at("stats").at("visible");
    r.data["trajectory_source"] = "native; not independent validation";
    return r;
}
} // namespace studio::external
