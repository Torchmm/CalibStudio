#include "ViState.hpp"
#include "rig/RigGeometry.hpp"
#include "core/CalibrationService.hpp"
namespace studio::vi {
using mono::J;
void attachRig(J &initial, const J &config, const mono::fs::path &base, const ImuChannel &imu,
               mono::Job &job) {
    auto &rig = config.at("rig");
    J result = {{"reference", rig.at("reference")}, {"members", J::array()}};
    auto &main = config.at("camera");
    Ns end = initial.at("timing").at("windows").back().at("last_ns");
    for (auto &m : rig.at("members")) {
        J extra = {{"id", m.at("id")},
                   {"T_R_C", m.at("T_R_C")},
                   {"clock", m.at("clock")},
                   {"clock_evidence", m.value("clock_evidence", "")}};
        if (m.contains("camera")) {
            auto &cam = m.at("camera");
            if (cam.at("target") != main.at("target") ||
                cam.value("layout", "studio") != main.value("layout", "studio"))
                throw std::invalid_argument("all cameras must observe the same fixed board");
            if (cam.value("shutter", "unknown") != "global")
                throw std::invalid_argument("global shutter required");
            auto motion = boardRates(cam, base, job);
            extra["profile"] = cam.at("profile");
            extra["frames"] = std::move(motion.frames);
            if (m.at("clock") == "independent") {
                // Never initialize an independent clock using the primary score segment.
                while (!motion.rates.empty() && motion.rates.back().end > end)
                    motion.rates.pop_back();
                try {
                    auto timing = searchLag(imu, motion, config.value("lag", J::object()), job);
                    if (timing.at("unique").get<bool>())
                        extra["initial_ms"] = timing.at("delta_ms");
                    else
                        extra["reason"] = timing.at("reason");
                    extra["peaks"] = timing.at("peaks");
                } catch (const std::invalid_argument &e) {
                    extra["reason"] = e.what();
                }
            }
        }
        result["members"].push_back(std::move(extra));
    }
    initial["rig"] = std::move(result);
}
void prepareRig(Installation &s, const J &rig, const Settings &cfg, const Frames &fit, const Frames &hold) {
    std::set<std::string> names{rig.at("reference").get<std::string>()};
    if (names.count("") || !rig.at("members").is_array() || rig.at("members").empty())
        throw std::invalid_argument("rig reference and members required");
    for (auto &m : rig.at("members")) {
        int slot = int(s.others.size());
        auto &extra = s.others.emplace_back();
        extra.id = m.at("id");
        if (extra.id.empty() || !names.insert(extra.id).second)
            throw std::invalid_argument("duplicate camera");
        auto &matrix = m.at("T_R_C");
        if (matrix.size() != 4 || matrix.at(3) != J::array({0, 0, 0, 1}))
            throw std::invalid_argument("expected homogeneous T_R_C");
        auto rc = studio::rig::decode(matrix);
        extra.rc = expSO3<double>({rc.a[0], rc.a[1], rc.a[2]});
        extra.t = vector3(rc.t());
        extra.shared = m.at("clock") == "shared";
        if (extra.shared && m.value("clock_evidence", "").empty())
            throw std::invalid_argument("shared clock evidence required");
        if (!extra.shared && m.at("clock") != "independent")
            throw std::invalid_argument("unknown rig clock mode");
        if (!m.contains("frames") || (!extra.shared && !m.contains("initial_ms"))) {
            extra.reason = m.value("reason", "no_direct_channel");
            continue;
        }
        extra.k = mono::loadCamera(m.at("profile"));
        extra.shift = extra.shared ? s.shift : m.at("initial_ms").get<double>() * .001;
        auto center = std::llround(extra.shift * 1.e9);
        extra.lo = extra.shared ? cfg.lo : center - 4000000;
        extra.hi = extra.shared ? cfg.hi : center + 4000000;
        auto inside = [&](const Frames &v, Ns t) {
            return addNs(t, extra.lo) >= addNs(v.front().time, cfg.lo) &&
                   addNs(t, extra.hi) <= addNs(v.back().time, cfg.hi);
        };
        int index = 0;
        for (auto &f : m.at("frames")) {
            if (!f.contains("T_camera_board"))
                continue;
            Ns t = f.at("time_ns");
            Frame obs{f.at("sequence"), t, Quatd::Identity(), Vec3::Zero(), &f.at("observations"), slot};
            if (inside(fit, t))
                extra.train.push_back(obs);
            if (inside(hold, t)) {
                if (index++ % 5 == 2)
                    extra.score.push_back(obs);
                else
                    extra.held.push_back(obs);
            }
        }
        if (extra.train.size() < 8) {
            extra.reason = "insufficient_common_observations";
            extra.train.clear();
        } else if (extra.score.size() < 2)
            extra.reason = "insufficient_independent_holdout";
    }
}
void summarizeRig(J &out, const Installation &s, const J &spec) {
    auto &fit = out.at("training"), &held = out.at("holdout");
    auto root = rig::decode(out.at("T_I_C"));
    out["task"] = "rig_vi_solve";
    out["T_I_R"] = out.at("T_I_C");
    out["T_R_I"] = out.at("T_C_I");
    out["reference"] = spec.at("reference");
    auto &cameras = out["cameras"];
    cameras[spec.at("reference").get<std::string>()] = {
        {"direct", true},
        {"source", "reference"},
        {"T_I_C", out["T_I_C"]},
        {"T_C_I", out["T_C_I"]},
        {"delta_ms", out["delta_ms"]},
        {"fit_points", fit.at("metrics").at("pixels").at("samples")},
        {"holdout_rms_px", held.at("rms_px")},
        {"first_ns", fit.at("first_ns")},
        {"last_ns", fit.at("last_ns")}};
    int direct = 1;
    for (auto &m : s.others) {
        auto axis = logSO3(m.rc);
        auto ic = rig::compose(root, mono::Pose({axis[0], axis[1], axis[2]}, {m.t[0], m.t[1], m.t[2]}));
        bool use = !m.train.empty();
        J row = {{"direct", use},
                 {"source", use ? "raw_corners" : "rig_derived"},
                 {"clock", m.shared ? "shared" : "independent"},
                 {"delta_ms", m.shared ? out.at("delta_ms")
                              : use    ? J(m.shift * 1.e3)
                                       : J(nullptr)},
                 {"reason", m.reason},
                 {"T_I_C", rig::matrix(ic)},
                 {"T_C_I", rig::matrix(rig::inverse(ic))},
                 {"fit_points", 0},
                 {"holdout_rms_px", nullptr}};
        if (use) {
            ++direct;
            row["fit_points"] = fit.at("metrics").at("pixels/" + m.id).at("samples");
            row["first_ns"] = m.train.front().time;
            row["last_ns"] = m.train.back().time;
            if (!m.score.empty())
                row["holdout_rms_px"] = held.at("additional").at(m.id).at("rms_px");
            if (m.score.size() < 2 || row.at("holdout_rms_px").get<double>() >= 2.) {
                out["usable"] = false;
                out["status"] = "review_rig_holdout";
            }
        }
        cameras[m.id] = std::move(row);
    }
    out["direct_count"] = direct;
}
} // namespace studio::vi
