#include "ViChecks.hpp"
#include "core/CalibrationService.hpp"
#include "trajectory/Spline.hpp"
#include "rig/RigGeometry.hpp"
namespace studio::vi {
using namespace mono;
using namespace trajectory;
namespace {
Vec3 vec(const J &r) {
    return Vec3(r.at(0).get<double>(), r.at(1).get<double>(), r.at(2).get<double>());
}
J xyz(const Vec3 &v) {
    return {v[0], v[1], v[2]};
}
Spline restore(const J &fit) {
    auto &ctrl = fit.at("controls");
    Spline s({fit.at("first_ns"), fit.at("step_ns"), int(ctrl.size())});
    for (size_t i = 0; i < ctrl.size(); i++) {
        auto &q = ctrl[i].at("q_xyzw");
        s.q[i] =
            Quatd(q.at(3).get<double>(), q.at(0).get<double>(), q.at(1).get<double>(), q.at(2).get<double>());
        s.p[i] = vec(ctrl[i].at("p"));
        if (std::abs(s.q[i].norm() - 1.) > 1.e-6)
            throw std::invalid_argument("invalid control rotation");
    }
    return s;
}
string reference(const J &d) {
    auto &c = d.at("seed").at("request").at("camera");
    return d.value(
        "reference",
        c.value("sensor_id", fs::u8path(c.at("timing").get<string>()).parent_path().filename().u8string()));
}
} // namespace
J readResult(const fs::path &dir) {
    auto raw = bytes(dir / "vi.json");
    if (digest(raw) != bytes(dir / "vi.sha256"))
        throw std::invalid_argument("VI digest mismatch");
    auto d = J::parse(raw);
    if (d.at("task") != "vi_solve" && d.at("task") != "rig_vi_solve")
        throw std::invalid_argument("VI report required");
    return d;
}
J channelsForReview(const J &d) {
    if (d.contains("cameras"))
        return d.at("cameras");
    return {{reference(d),
             {{"direct", true},
              {"T_I_C", d.at("T_I_C")},
              {"delta_ms", d.at("delta_ms")},
              {"holdout_rms_px", d.at("holdout").at("rms_px")}}}};
}
J check(const J &d, const J &other, string id, Perturbation p) {
    auto primary = reference(d);
    if (id.empty())
        id = primary;
    auto cameras = channelsForReview(d);
    auto &row = cameras.at(id);
    if (row.at("direct") != true)
        throw std::invalid_argument("no direct camera observations");
    if (!(norm(p.degrees) <= 45 && norm(p.mm) <= 500 && std::abs(p.ms) <= 100))
        throw std::invalid_argument("perturbation outside review range");
    auto &held = d.at("holdout");
    auto &validation = id == primary ? held : held.at("additional").at(id);
    auto &seed = d.at("seed");
    auto *frames = &seed.at("timing").at("frames");
    auto *profile = &seed.at("request").at("camera").at("profile");
    if (id != primary) {
        for (auto &m : seed.at("rig").at("members"))
            if (m.at("id") == id) {
                frames = &m.at("frames");
                profile = &m.at("profile");
            }
    }
    auto k = loadCamera(*profile);
    auto est = rig::decode(row.at("T_I_C"));
    auto r = Pose(p.degrees * (CV_PI / 180.), {}).rot() * est.rot();
    auto t = est.t() + p.mm * .001;
    auto shift = std::llround((row.at("delta_ms").get<double>() + p.ms) * 1.e6);
    auto curve = restore(held);
    std::set<int> ids = validation.at("score_ids").get<std::set<int>>();
    if (ids.empty())
        throw std::invalid_argument("empty validation");
    size_t n = 0;
    double ss = 0;
    J detail = J::array();
    for (auto &f : *frames) {
        if (!ids.erase(f.at("sequence").get<int>()))
            continue;
        auto time = addNs(f.at("time_ns"), shift);
        auto s = curve.at(time);
        if (!s || time > held.at("last_ns").get<Ns>())
            throw std::invalid_argument("offset outside common time support");
        double local = 0;
        for (auto &point : f.at("observations")) {
            Vec3 x(point.at(1).get<double>(), point.at(2).get<double>(), point.at(3).get<double>());
            Vec3 v = s->q.conjugate() * (x - s->p);
            V c = r.t() * (V(v.x(), v.y(), v.z()) - t);
            P pixel;
            if (!k.project(c, pixel))
                throw std::invalid_argument("invalid projection after perturbation");
            double du = pixel.x - point.at(4).get<double>(), dv = pixel.y - point.at(5).get<double>();
            local += du * du + dv * dv;
            n++;
        }
        ss += local;
        detail.push_back({{"id", f.at("sequence")},
                          {"time_ns", time},
                          {"rms_px", std::sqrt(local / f.at("observations").size())}});
    }
    if (!n || !ids.empty() || n != validation.at("score_points").get<size_t>())
        throw std::invalid_argument("inconsistent score IDs");
    J out = {{"task", "vi_check"},
             {"schema_version", 2},
             {"camera", id},
             {"points", n},
             {"rms_px", std::sqrt(ss / n)},
             {"baseline_px", validation.at("rms_px")},
             {"frames", detail},
             {"manual", norm(p.degrees) + norm(p.mm) + std::abs(p.ms) > 0},
             {"trial_offset_ms", p.ms},
             {"trial_mm", {p.mm[0], p.mm[1], p.mm[2]}},
             {"trial_deg", {p.degrees[0], p.degrees[1], p.degrees[2]}}};
    if (!other.empty()) {
        auto second = channelsForReview(other);
        out["independent_recordings"] =
            seed.at("timing").at("sha256") != other.at("seed").at("timing").at("sha256") &&
            (d.at("holdout").at("last_ns") < other.at("training").at("first_ns") ||
             other.at("holdout").at("last_ns") < d.at("training").at("first_ns"));
        for (auto &[key, a] : cameras.items())
            if (second.contains(key)) {
                auto &b = second.at(key);
                auto x = rig::decode(a.at("T_I_C")), y = rig::decode(b.at("T_I_C"));
                J delta = nullptr;
                if (a.at("delta_ms").is_number() && b.at("delta_ms").is_number())
                    delta = b.at("delta_ms").get<double>() - a.at("delta_ms").get<double>();
                out["repeatability"][key] = {
                    {"angle_deg", norm(rig::logRotation(y.rot() * x.rot().t())) * 180. / CV_PI},
                    {"lever_mm", norm(y.t() - x.t()) * 1.e3},
                    {"delta_ms", delta},
                    {"direct_both", a.at("direct") == true && b.at("direct") == true},
                    {"holdout_a_px", a.at("holdout_rms_px")},
                    {"holdout_b_px", b.at("holdout_rms_px")}};
            }
        if (!out.contains("repeatability"))
            throw std::invalid_argument("no common camera ID");
    }
    return out;
}
J traces(const J &d, bool holdout) {
    auto &fit = d.at(holdout ? "holdout" : "training");
    auto curve = restore(fit);
    Ns first = fit.at("first_ns"), last = fit.at("last_ns"), step = fit.at("bias_step_ns");
    auto &bias = fit.at("bias");
    auto g = vec(d.at("gravity_world_m_s2"));
    J rows = J::array();
    auto append = [&](Ns t, const J &measured) {
        if (t < first || t > last)
            return;
        auto s = curve.at(t);
        if (!s || bias.size() < 2 || step <= 0)
            throw std::invalid_argument("invalid trajectory support");
        auto dt = subtractNs(t, first);
        size_t i = std::min<size_t>(bias.size() - 2, dt / step);
        double u = double(dt - Ns(i) * step) / step;
        auto lerp = [&](string key) -> Vec3 {
            return (1. - u) * vec(bias.at(i).at(key)) + u * vec(bias.at(i + 1).at(key));
        };
        auto bg = lerp("gyro"), ba = lerp("accel");
        J row = {{"t", secondsSince(t, first)},       {"p", xyz(s->p)}, {"gyro", xyz(s->omega + bg)},
                 {"accel", xyz(s->specific(g) + ba)}, {"bg", xyz(bg)},  {"ba", xyz(ba)}};
        if (!measured.empty()) {
            row["gyro_residual"] = xyz(vec(measured.at(1)) - s->omega - bg);
            row["accel_residual"] = xyz(vec(measured.at(2)) - s->specific(g) - ba);
        }
        rows.push_back(std::move(row));
    };
    if (d.contains("raw_imu"))
        for (auto &r : d.at("raw_imu"))
            append(r.at(0), r);
    else
        for (Ns t = first; t <= last; t = addNs(t, curve.grid.step))
            append(t, J());
    return rows;
}
} // namespace studio::vi
