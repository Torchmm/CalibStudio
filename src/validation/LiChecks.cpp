#include "LiChecks.hpp"
namespace studio::li {
using rig::require;
namespace {
J v(V p) {
    return {p[0], p[1], p[2]};
}
} // namespace
J review(const vector<Scan> &scans, const Sweeps &world, const vector<Link> &fit, const vector<Link> &held,
         const std::set<int> &test, const ImuChannel &imu, Ns delta) {
    vector<vector<Link>> perScan(scans.size());
    std::map<string, vector<Link>> bins;
    for (auto src : {&fit, &held})
        for (auto &l : *src) {
            require(!l.sources.count(l.scan), "self association");
            for (int id : l.sources)
                require(!test.count(id), "held scan contributed to map");
            perScan.at(l.scan).push_back(l);
            if (src != &held)
                continue;
            auto n = l.normal;
            int axis = 0;
            for (int k = 1; k < 3; k++)
                if (std::abs(n[k]) > std::abs(n[axis]))
                    axis = k;
            bins[string(1, "xyz"[axis])].push_back(l);
        }
    J frames = J::array(), signals = J::array(), directions = J::object();
    for (auto &[name, links] : bins)
        directions[name] = summarize(links);
    for (int i = 0; i < int(scans.size()); i++) {
        auto &s = scans[i];
        auto &rows = world[i];
        J sample = J::array();
        for (size_t j = 0; j < rows.size(); j += std::max<size_t>(1, (rows.size() + 499) / 500)) {
            auto &r = rows[j];
            auto &p = r.raw;
            sample.push_back({p.index, subtractNs(*p.time, s.stamp), p.ring ? J(*p.ring) : J(nullptr),
                              v(p.xyz), v(r.ref)});
        }
        frames.push_back({{"id", s.id},
                          {"stamp_ns", s.stamp},
                          {"held", bool(test.count(i))},
                          {"count", rows.size()},
                          {"points", std::move(sample)},
                          {"plane", summarize(perScan.at(i))}});
    }
    for (auto &r : imu.rows)
        if (r.time >= addNs(scans.front().stamp, delta) && r.time <= addNs(scans.back().stamp, delta))
            signals.push_back({r.time, v(r.gyro), v(r.accel)});
    return {{"frames", std::move(frames)},
            {"imu", std::move(signals)},
            {"direction", directions},
            {"display_sample_limit", 500}};
}
J checks(const J &r, const J &other) {
    require(r.at("task") == "li_solve" && r.contains("review"), "solved LI run required");
    auto pose = rig::decode(r.at("T_I_L"));
    auto id = r.at("holdout_ids").get<std::set<string>>();
    for (auto &s : r.at("training_ids"))
        require(!id.count(s.get<string>()), "LI split overlap");
    size_t total = 0;
    double sum = 0;
    for (auto &f : r.at("review").at("frames")) {
        bool held = f.at("held");
        require(bool(id.count(f.at("id").get<string>())) == held, "split ledger mismatch");
        if (!held)
            continue;
        auto &score = f.at("plane");
        size_t n = score.at("count");
        total += n;
        if (n)
            sum += n * std::pow(score.at("after_rms_m").get<double>(), 2);
    }
    auto &h = r.at("holdout");
    require(total == h.at("count") &&
                (!total || std::abs(sqrt(sum / total) - h.at("after_rms_m").get<double>()) < 1.e-9),
            "LI readback residual mismatch");
    J result = {{"task", "li_check"}, {"held", id.size()},
                {"holdout", h},       {"direction", r.at("review").at("direction")},
                {"repeat", nullptr},  {"verified", false}};
    if (!other.empty()) {
        require(other.at("task") == "li_solve" && other.at("usable") == true && r.at("usable") == true,
                "two supported solutions required");
        auto second = rig::decode(other.at("T_I_L"));
        bool different =
            r.at("index_digest") != other.at("index_digest") && r.at("imu_digest") != other.at("imu_digest");
        require(different, "same raw input cannot establish repeatability");
        result["repeat"] = {
            {"angle_deg", norm(rig::logRotation(pose.rot() * second.rot().t())) * 180 / CV_PI},
            {"lever_mm", 1000 * norm(pose.t() - second.t())},
            {"delta_difference_ms", r.at("delta_ms").get<double>() - other.at("delta_ms").get<double>()},
            {"independent_capture_confirmed", false}};
    }
    return result;
}
} // namespace studio::li
