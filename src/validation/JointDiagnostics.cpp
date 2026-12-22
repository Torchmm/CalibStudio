#include "Observability.hpp"
#include "time/Diagnostics.hpp"
#include "core/CalibrationService.hpp"
namespace studio::validation {
using rig::require;
J inspectScene(const J &cfg, const fs::path &base, Job &job) {
    auto channels = analyzeChannels(cfg, base, job);
    require(channels.streams.size() == 1 && channels.streams.front().acceleration,
            "one six-axis sensor required");
    auto &imu = channels.streams.front();
    vector<V> w;
    for (auto &row : imu.rows)
        if (!row.flags)
            w.push_back(row.gyro);
    auto dir = base / fs::u8path(cfg.at("cloud").get<string>());
    auto cloud = openCloud(dir);
    auto &scans = cloud.at("scans");
    auto held = cfg.value("holdout_ids", std::set<string>{});
    J rows = J::array();
    int one = 0, two = 0, insufficient = 0, badTime = 0;
    for (size_t i = 0; i < scans.size(); i++) {
        auto &s = scans.at(i);
        if (held.count(s.at("id").get<string>()))
            continue;
        job.check();
        if (!s.at("dynamic_eligible").get<bool>())
            badTime++;
        li::SurfelMap map({.25, .4, .65});
        for (size_t j = 0; j < s.at("blocks").size(); j++)
            for (auto &p : cloudBlock(dir, cloud, i, j, job))
                if (norm(p.xyz) > .4 && norm(p.xyz) < 200)
                    map.insert(int(p.index % 2), p.xyz);
        // Split the raw samples by parity to require support from both halves.
        map.finish();
        vector<V> n;
        // Select one scale before testing directions. Never count the same returns at multiple scales.
        auto level = std::max_element(map.levels.begin(), map.levels.end(), [](const auto &a, const auto &b) {
            return a.patches.size() < b.patches.size();
        });
        for (auto &[key, patch] : level->patches)
            n.push_back(patch.normal);
        auto d = excitation({}, {}, n);
        auto &a = d.at("warnings");
        one += a.contains("single_plane");
        two += a.contains("corridor");
        insufficient += a.contains("few_planes");
        rows.push_back({{"scan", s.at("id")},
                        {"eligible", s.at("dynamic_eligible")},
                        {"normal_samples", n.size()},
                        {"cell_m", level->cell},
                        {"normal_moment", d.at("normal_moment")},
                        {"weak_axis_laser", d.at("weak_translation_axis")}});
    }
    require(!rows.empty(), "no training scans");
    auto d = excitation(w, {}, {});
    auto &a = d["warnings"];
    a.erase("few_planes");
    if (2 * one > int(rows.size()))
        a["single_plane"] = "多数扫描只有单一法向，增加不同朝向平面";
    else if (2 * (one + two) > int(rows.size()))
        a["corridor"] = "多数扫描缺独立法向，补采端墙";
    else if (2 * insufficient >= int(rows.size()))
        a["few_planes"] = "缺少可用局部平面";
    if (badTime)
        a["point_time"] = "检查原始发射时序和单位";
    d.erase("weak_translation_axis");
    d.erase("normal_moment");
    d.erase("normal_samples");
    d.update(J{{"task", "scene_check"},
               {"scope", "raw per-scan laser axes and uncorrected gyro only"},
               {"verified", false},
               {"single_plane_scans", one},
               {"corridor_scans", two},
               {"insufficient_scans", insufficient},
               {"ineligible_scans", badTime},
               {"scans", rows},
               {"imu_digest", imu.info.at("sha256")},
               {"index_digest", bytes(dir / "cloud.sha256")}});
    return d;
}
J report(const J &run, const J &priors) {
    require(run.at("task") == "lvi_solve" && priors.is_object(),
            "expected joint result and prior standard deviations");
    if (run.contains("sessions")) {
        J out = {
            {"sessions", J::array()}, {"verified", false}, {"scope", "per recording at common estimate"}};
        for (auto &s : run.at("sessions"))
            out["sessions"].push_back(report(s, priors));
        out["resampling"] = run.value("resampling", J(nullptr));
        return out;
    }
    require(run.contains("observability"), "requires J06 solver output; rerun joint solve");
    auto d = run.at("observability");
    if (!priors.empty()) {
        J tangent = J::object();
        for (auto &[k, v] : priors.items()) {
            require(v.is_number(), "expected standard deviation in degrees, mm or ms");
            tangent[k] = v.get<double>() * (k.rfind("R_", 0) == 0 ? CV_PI / 360. : .001);
        }
        auto alt =
            diagnose(d.at("data"), d.at("with_priors"), d.at("parameters").get<vector<string>>(), tangent);
        d["sensitivity"] = {{"sigma_deg_mm_ms", priors},
                            {"prior_fraction", alt.at("prior_fraction")},
                            {"prior_dependent", alt.at("prior_dependent")},
                            {"with_priors", alt.at("with_priors")},
                            {"applied_to_fit", false}};
    }
    d["session"] = run.at("session");
    d["verified"] = false;
    return d;
}
} // namespace studio::validation
