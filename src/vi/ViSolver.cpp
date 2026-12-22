#include "ViState.hpp"
#include "time/Diagnostics.hpp"
#include "core/CalibrationService.hpp"
#include "rig/RigGeometry.hpp"
#include "io/PublishDirectory.hpp"
#include "Allan.hpp"
namespace studio::vi {
using mono::J;
namespace {
mono::Pose asPose(Quatd q, const Vec3 &t) {
    auto v = logSO3(q);
    return {{v[0], v[1], v[2]}, {t[0], t[1], t[2]}};
}
Frame frame(const J &f) {
    auto wc = rig::inverse(rig::decode(f.at("T_camera_board")));
    return {f.at("sequence"), f.at("time_ns"), expSO3<double>({wc.a[0], wc.a[1], wc.a[2]}), vector3(wc.t()),
            &f.at("observations")};
}
Noise noise(const J &profile, int begin) {
    Noise n;
    for (int i = 0; i < 3; i++) {
        auto &axis =
            profile.at("axes").at(profile.at("profile").at("axis_order").at(i + begin).get<std::string>());
        n.density[i] = axis.at("N").at("value");
        n.walk[i] = axis.at("K").at("value");
    }
    return n;
}
} // namespace
J solveMotion(const J &initial, const mono::Camera &k, const ImuChannel &imu, const J &o, mono::Job &job) {
    if (!initial.at("usable").get<bool>())
        throw std::invalid_argument("VI initialization rejected: " + initial.at("reason").get<std::string>());
    auto &lag = initial.at("timing");
    if (!imu.acceleration || imu.paired || lag.at("sha256") != imu.info.at("sha256"))
        throw std::invalid_argument("missing or stale six-axis data");
    if (lag.at("segments") != 1)
        throw std::invalid_argument("split IMU at gaps before solving");
    Settings cfg;
    cfg.fixed = o.contains("fixed_ms");
    int h = o.value("step_ms", 20), bias = o.value("bias_step_ms", 1000);
    cfg.iterations = o.value("iterations", 20);
    cfg.pixel = o.value("sigma_px", .35);
    double mag = o.value("gravity_m_s2", 9.80665);
    if (h < 5 || h > 100 || bias < h || bias > 60000 || cfg.iterations < 1 || cfg.iterations > 200 ||
        !(cfg.pixel > 0 && mag > 9. && mag < 11.))
        throw std::invalid_argument("invalid VI solver options");
    cfg.step = h * 1000000LL;
    cfg.biasStep = bias * 1000000LL;
    auto profile = importNoise(o.at("noise"));
    cfg.gyro = noise(profile, 0);
    cfg.acc = noise(profile, 3);
    cfg.vision = {o.value("visual_huber", 2.)};
    cfg.angular = {o.value("gyro_huber", 4.)};
    cfg.force = {o.value("accel_huber", 4.)};
    Installation s;
    s.shift = (cfg.fixed ? o.at("fixed_ms") : initial.at("delta_ms")).get<double>() * .001;
    double pad = o.value("refine_ms", 4.);
    if (!(pad > 0 && pad <= 100))
        throw std::invalid_argument("invalid time refinement range");
    double lo = lag.at("curve").front().at("delta_ms").get<double>(),
           hi = lag.at("curve").back().at("delta_ms").get<double>();
    if (s.shift < lo * .001 || s.shift > hi * .001)
        throw std::invalid_argument("offset outside scanned support");
    cfg.lo = std::llround(std::max(lo, s.shift * 1000 - (cfg.fixed ? 0. : pad)) * 1.e6);
    cfg.hi = std::llround(std::min(hi, s.shift * 1000 + (cfg.fixed ? 0. : pad)) * 1.e6);
    Mat r;
    for (int i = 0; i < 3; ++i)
        r.row(i) = vector3(initial.at("R_I_C")[i]).transpose();
    s.ic = Quatd(r);
    s.bg = vector3(initial.at("gyro_bias_rad_s"));
    Ns first = lag.at("series").front().at("begin_ns"), end = lag.at("windows").back().at("last_ns");
    Ns last = lag.at("series").back().at("end_ns"), start = last;
    for (auto &v : lag.at("series"))
        if (v.at("split") == "holdout") {
            start = v.at("begin_ns");
            break;
        }
    Frames train, held, score;
    int index = 0;
    for (auto &f : lag.at("frames")) {
        if (!f.contains("T_camera_board"))
            continue;
        auto obs = frame(f);
        if (obs.time >= first && obs.time <= end)
            train.push_back(obs);
        if (obs.time >= start && obs.time <= last) {
            if (index++ % 5 == 2)
                score.push_back(obs);
            else
                held.push_back(obs);
        }
    }
    if (train.size() < 32 || held.size() < 7 || score.size() < 2)
        throw std::invalid_argument("insufficient independent frames");
    auto linear = initialize(s, train, imu, mag);
    if (initial.contains("rig"))
        prepareRig(s, initial.at("rig"), cfg, train, held);
    auto fit = adjust(s, train, {}, k, imu, cfg, false, job);
    auto frozen = s;
    auto validation = adjust(frozen, held, score, k, imu, cfg, true, job);
    if (fit.at("last_ns").get<Ns>() >= validation.at("first_ns").get<Ns>())
        throw std::logic_error("holdout leakage");
    auto pose = asPose(s.ic, s.lever);
    bool excitation =
        fit.at("position_spread_m").get<double>() > .02 && linear.at("singular_ratio").get<double>() > 1.e-4;
    bool stable = fit.at("status") == "converged" && validation.at("status") == "converged";
    bool quality = validation.at("rms_px").get<double>() < 2.;
    J result = {{"schema_version", 2},
                {"task", "vi_solve"},
                {"usable", stable && quality && excitation},
                {"status", !excitation ? "weak_translation"
                           : !stable   ? "review_convergence"
                           : !quality  ? "review_holdout"
                                       : "converged"},
                {"lever_verified", excitation && stable && quality},
                {"T_I_C", rig::matrix(pose)},
                {"T_C_I", rig::matrix(rig::inverse(pose))},
                {"delta_ms", s.shift * 1.e3},
                {"time_mode", cfg.fixed ? "fixed" : "estimated"},
                {"direction", "t_imu=t_camera+delta"},
                {"gravity_world_m_s2", xyz(s.gravity)},
                {"gyro_bias_rad_s", xyz(s.bg)},
                {"accel_bias_m_s2", xyz(s.ba)},
                {"initialization", linear},
                {"options", o},
                {"training", std::move(fit)},
                {"holdout", std::move(validation)}};
    if (initial.contains("rig"))
        summarizeRig(result, s, initial.at("rig"));
    return result;
}
J solve(const J &request, const mono::fs::path &base, mono::Job &job) {
    if (request.at("camera").value("shutter", "unknown") != "global")
        throw std::invalid_argument("verified global shutter required for VI");
    auto initial = seed(request, base, job);
    auto channels = analyzeChannels(request, base, job);
    if (request.contains("rig"))
        attachRig(initial, request, base, channels.streams.at(0), job);
    auto out = solveMotion(initial, mono::loadCamera(request.at("camera").at("profile")),
                           channels.streams.at(0), request.at("vi"), job);
    for (auto &r : channels.streams.at(0).rows)
        out["raw_imu"].push_back({r.time, xyz(vector3(r.gyro)), xyz(vector3(r.accel))});
    out["seed"] = std::move(initial);
    return out;
}
void save(const J &out, const mono::fs::path &dest, mono::Job &job) {
    job.check();
    if (dest.filename().empty() || mono::fs::exists(dest))
        throw std::invalid_argument("new VI directory required");
    auto temp = dest;
    temp += ".tmp-" + std::to_string(cv::getTickCount());
    if (!mono::fs::create_directories(temp))
        throw std::runtime_error("cannot create VI stage");
    try {
        auto raw = out.dump();
        mono::writeFile(temp / "vi.json", raw);
        mono::writeFile(temp / "vi.sha256", mono::digest(raw));
        if (J::parse(mono::bytes(temp / "vi.json")) != out)
            throw std::runtime_error("VI readback failed");
        publishDirectory(temp, dest, job);
    } catch (...) {
        std::error_code error;
        mono::fs::remove_all(temp, error);
        throw;
    }
}
} // namespace studio::vi
