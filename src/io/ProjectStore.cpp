#include "core/CalibrationService.hpp"
namespace mono {
J projectData(const Request &r, const RunSet &s, fs::path base) {
    J j = {{"version", 1},
           {"detected", {r.detectedCols, r.detectedRows}},
           {"root",
            (fs::relative(r.root, base).empty() ? r.root : fs::relative(r.root, base)).generic_u8string()},
           {"board", boardJson(r.board)},
           {"step_m", r.board.step},
           {"options", r.options},
           {"size", {r.w, r.h}},
           {"key", s.fingerprint},
           {"id", s.id},
           {"final", s.finalModel},
           {"recommended", s.recommended},
           {"runs", J::object()},
           {"frames", J::array()}};
    if (!r.measurement.empty())
        j["measurement_roi"] = regionBounds(r.measurement);
    for (auto &f : r.frames) {
        J uv = J::array();
        for (auto p : f.uv)
            uv.push_back({p.x, p.y});
        j["frames"].push_back({f.id,     f.path,     f.hash,        f.group,    f.split,
                               f.reason, f.method,   f.enabled,     f.w,        f.h,
                               f.depth,  f.channels, f.orientation, f.sharp,    f.light,
                               f.area,   f.center.x, f.center.y,    f.excluded, uv});
    }
    for (auto &[id, a] : s.runs) {
        J data = {{"doc", a.doc}, {"log", a.log}};
        if (a.ok())
            for (auto &[part, e] : a.eval) {
                auto &v = data["results"][part];
                v = {{"poses", J::array()}, {"points", J::array()}};
                for (auto &[idx, p] : e.poses)
                    v["poses"].push_back({idx.first, idx.second, p.a});
                for (auto &p : e.points)
                    v["points"].push_back(
                        {p.id, p.corner, p.fold, p.obs.x, p.obs.y, p.pred.x, p.pred.y, p.valid, p.radius});
            }
        data["checksum"] = digest(data.dump());
        j["runs"][id] = data;
    }
    return j;
}
bool restore(const J &j, Request &r, RunSet &s, fs::path base) {
    r = {};
    s = {};
    if (j.at("version") != 1)
        throw std::invalid_argument("project version");
    r.root = base / fs::u8path(j.at("root").get<string>());
    r.options = j.at("options");
    r.w = j.at("size").at(0);
    r.h = j.at("size").at(1);
    if (j.contains("measurement_roi"))
        r.measurement = parseRegion(j.at("measurement_roi"), r.w, r.h);
    auto b = j.at("board");
    r.board = {b.at("inner_cols"), b.at("inner_rows"), j.at("step_m")};
    bool fresh = true;
    if (j.contains("detected")) {
        r.detectedCols = j.at("detected").at(0);
        r.detectedRows = j.at("detected").at(1);
    }
    for (auto &t : j.at("frames")) {
        auto &f = r.frames.emplace_back();
        int i = 0;
        auto get = [&](auto &x) { t.at(i++).get_to(x); };
        get(f.id);
        get(f.path);
        get(f.hash);
        get(f.group);
        get(f.split);
        get(f.reason);
        get(f.method);
        get(f.enabled);
        get(f.w);
        get(f.h);
        get(f.depth);
        get(f.channels);
        get(f.orientation);
        get(f.sharp);
        get(f.light);
        get(f.area);
        get(f.center.x);
        get(f.center.y);
        get(f.excluded);
        for (auto &p : t.at(i))
            f.uv.emplace_back(p.at(0).get<double>(), p.at(1).get<double>());
        if (digest(bytes(r.root / fs::u8path(f.path))) != f.hash) {
            fresh = false;
            f.reason = "source changed";
            f.uv.clear();
        }
    }
    s.id = j.at("id");
    s.recommended = j.at("recommended");
    s.finalModel = j.at("final");
    s.fingerprint = j.at("key");
    for (auto &[id, data] : j.at("runs").items()) {
        if (std::find(models.begin(), models.end(), id) == models.end())
            throw std::invalid_argument("unknown model");
        auto &a = s.runs[id];
        a.doc = data.at("doc");
        a.log = data.at("log");
        if (!a.doc.contains("parameters"))
            continue;
        auto snapshot = data;
        if (snapshot.contains("checksum")) {
            auto checksum = snapshot.at("checksum");
            snapshot.erase("checksum");
            if (checksum != digest(snapshot.dump()))
                throw std::invalid_argument("snapshot checksum mismatch");
        }
        a.seed.k = loadCamera(a.doc);
        if (!a.ok() || a.doc.at("model") != id || a.doc.at("observation_key") != s.fingerprint ||
            a.doc.at("run_id") != s.id + "-" + id ||
            a.log.at("stages").back().at("parameters") != a.seed.k.params())
            throw std::invalid_argument("inconsistent project result");
        for (auto &[part, v] : data.at("results").items()) {
            auto &e = a.eval[part];
            e.summary = a.doc.at(part);
            for (auto &p : v.at("poses")) {
                Pose pose;
                p.at(2).get_to(pose.a);
                e.poses[{p.at(0).get<string>(), p.at(1).get<int>()}] = pose;
            }
            for (auto &p : v.at("points"))
                e.points.push_back(
                    {p.at(0), p.at(1), p.at(2), {p.at(3), p.at(4)}, {p.at(5), p.at(6)}, p.at(7), p.at(8)});
        }
        for (auto &f : r.frames)
            if (f.active() && f.split == "fit" && a.eval["fit"].poses.count({f.id, -1}))
                a.seed.poses.push_back(a.eval["fit"].poses.at({f.id, -1}));
    }
    return fresh && key(r) == s.fingerprint;
}
} // namespace mono
