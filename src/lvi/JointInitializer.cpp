#include "JointInitializer.hpp"
#include "FeatureTracks.hpp"
#include "vi/ViState.hpp"
#include "time/Diagnostics.hpp"
#include "core/CalibrationService.hpp"
#include "io/PublishDirectory.hpp"
namespace studio::lvi {
using rig::require;
namespace {
J pairGeometry(const J &ic, const J &il) {
    auto c = rig::decode(ic), l = rig::decode(il);
    auto cl = rig::compose(rig::inverse(c), l);
    return {{"schema_version", 2}, {"task", "lvi_seed"},        {"verified", false},
            {"joint", false},      {"kind", "derived_preview"}, {"T_I_C", ic},
            {"T_I_L", il},         {"T_C_L", rig::matrix(cl)}};
}
} // namespace
J initialize(const J &cfg, const fs::path &base, Job &job) {
    if (cfg.value("mode", "") == "preview")
        return pairGeometry(cfg.at("T_I_C"), cfg.at("T_I_L"));
    require((cfg.value("mode", "") == "board" || cfg.value("mode", "") == "natural") &&
                !cfg.value("session", "").empty(),
            "named natural or board acquisition required");
    require(cfg.contains("camera") && cfg.contains("cloud") && cfg.contains("channels"),
            "three raw streams required");
    checkRig(cfg);
    auto &camera = cfg.at("camera");
    require(camera.value("shutter", "") == "global" && camera.at("profile").at("schema_version") == 1,
            "global camera with versioned intrinsics required");
    auto profile = digest(camera.at("profile").dump());
    require(cfg.value("profile_digest", profile) == profile, "stale camera calibration");
    loadCamera(camera.at("profile"));
    if (cfg.at("mode") == "natural")
        return naturalSeed(cfg, base, job);
    job.check("从相机原图及六轴数据求初值");
    auto visual = vi::seed(cfg, base, job);
    require(visual.at("usable") == true, "camera initialization rejected: " + visual.value("reason", ""));
    job.check("从原始扫描及六轴数据求初值");
    auto laser = li::seed(cfg, base, job);
    require(laser.at("usable") == true, "laser initialization rejected: " + laser.value("reason", ""));
    auto data = analyzeChannels(cfg, base, job);
    if (cfg.contains("rig"))
        vi::attachRig(visual, cfg, base, data.streams.at(0), job);
    auto a = alignSessions(visual, laser, data.streams.at(0), job);
    J result = pairGeometry(a.at("T_I_C"), laser.at("T_I_L"));
    result["kind"] = "aligned_seed";
    result["session"] = cfg.at("session");
    result["profile_digest"] = profile;
    result["world"] = "board";
    result["time_reference"] = "imu";
    result["camera_ms"] = visual.at("delta_ms");
    result["laser_ms"] = laser.at("delta_ms");
    result["alignment"] = std::move(a);
    result["visual"] = std::move(visual);
    result["laser"] = std::move(laser);
    return result;
}
J read(const fs::path &folder) {
    auto body = bytes(folder / "joint.json");
    require(digest(body) == bytes(folder / "joint.sha256"), "joint output damaged");
    return J::parse(body);
}
void save(const J &result, const fs::path &dest, Job &job) {
    job.check();
    require(!dest.filename().empty() && !fs::exists(dest), "new joint directory required");
    auto tmp = dest;
    tmp += ".tmp-" + std::to_string(cv::getTickCount());
    require(fs::create_directories(tmp), "cannot stage joint result");
    try {
        auto body = result.dump();
        writeFile(tmp / "joint.json", body);
        writeFile(tmp / "joint.sha256", digest(body));
        require(read(tmp) == result, "joint readback mismatch");
        publishDirectory(tmp, dest, job);
    } catch (...) {
        std::error_code ec;
        fs::remove_all(tmp, ec);
        throw;
    }
}
} // namespace studio::lvi
