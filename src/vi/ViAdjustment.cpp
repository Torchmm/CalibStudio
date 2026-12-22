#include "trajectory/SparseSolve.hpp"
#include "CameraSplineFactor.hpp"
namespace studio::vi {
using mono::J;
namespace {
struct Block {
    ceres::ResidualBlockId id;
    std::string name;
    Vec3 sigma;
    int n = 3;
};
J stats(ceres::Problem &problem, const std::vector<Block> &blocks) {
    struct Tally {
        double cost = 0, z = 0, raw = 0;
        size_t n = 0;
    };
    std::map<std::string, Tally> totals;
    for (auto &b : blocks) {
        std::vector<double> residuals(b.n);
        double cost = 0;
        if (!problem.EvaluateResidualBlock(b.id, false, nullptr, residuals.data(), nullptr) ||
            !problem.EvaluateResidualBlock(b.id, true, &cost, nullptr, nullptr))
            throw std::runtime_error("cannot evaluate VI residual");
        auto &s = totals[b.name];
        s.cost += cost;
        s.n += b.name.rfind("pixels", 0) == 0 ? b.n / 2 : 1;
        for (int i = 0; i < b.n; i++) {
            auto z = residuals[i], v = z * b.sigma[i % 3];
            s.z += z * z;
            s.raw += v * v;
        }
    }
    J result;
    for (auto &[key, s] : totals)
        result[key] = {
            {"samples", s.n}, {"rms", std::sqrt(s.raw / s.n)}, {"white_sse", s.z}, {"robust_cost", s.cost}};
    return result;
}
void addView(const Frame &f, Spline &curve, const Settings &cfg, const mono::Camera &k, Installation &s,
             ceres::Problem &problem, std::vector<Block> &blocks) {
    auto extra = f.slot < 0 ? nullptr : &s.others.at(f.slot);
    auto w = curve.grid.support(f.time, extra ? extra->lo : cfg.lo, extra ? extra->hi : cfg.hi);
    if (!w)
        throw std::invalid_argument("camera lacks full time support");
    auto params = curve.blocks(*w);
    params.push_back(s.ic.coeffs().data());
    params.push_back(s.lever.data());
    params.push_back(extra && !extra->shared ? &extra->shift : &s.shift);
    CameraSplineFactor factor{*w, k, {}, cfg.pixel};
    if (extra) {
        factor.rc = extra->rc;
        factor.offset = extra->t;
        factor.k = extra->k;
    }
    for (auto &r : *f.corners)
        factor.points.push_back(
            {Vec3(r.at(1).get<double>(), r.at(2).get<double>(), r.at(3).get<double>()), r.at(4), r.at(5)});
    int size = int(factor.points.size());
    auto *cost = new ceres::DynamicAutoDiffCostFunction<CameraSplineFactor, 8>(
        new CameraSplineFactor(std::move(factor)));
    for (int i = 0; i < w->count; i++)
        cost->AddParameterBlock(4);
    for (int i = 0; i < w->count; i++)
        cost->AddParameterBlock(3);
    cost->AddParameterBlock(4);
    cost->AddParameterBlock(3);
    cost->AddParameterBlock(1);
    cost->SetNumResiduals(2 * size);
    auto loss = cfg.vision;
    loss.huber *= std::sqrt(double(size));
    blocks.push_back({problem.AddResidualBlock(cost, loss.loss(), params),
                      extra ? "pixels/" + extra->id : "pixels", Vec3::Constant(cfg.pixel), 2 * size});
}
J scoreFrames(const Frames &frames, const Spline &curve, const mono::Camera &k, const Installation &s) {
    J ids = J::array();
    double ss = 0;
    size_t count = 0;
    for (auto &f : frames) {
        auto extra = f.slot < 0 ? nullptr : &s.others.at(f.slot);
        double shift = extra && !extra->shared ? extra->shift : s.shift;
        auto state = curve.at(addNs(f.time, std::llround(shift * 1.e9)));
        if (!state)
            throw std::runtime_error("score outside support");
        ids.push_back(f.id);
        for (auto &p : *f.corners) {
            Vec3 x(p[1].get<double>(), p[2].get<double>(), p[3].get<double>());
            Vec3 pc = s.ic.conjugate() * (state->q.conjugate() * (x - state->p) - s.lever);
            mono::P pixel;
            if (extra)
                pc = extra->rc.conjugate() * (pc - extra->t);
            if (!(extra ? extra->k : k).project({pc.x(), pc.y(), pc.z()}, pixel))
                throw std::runtime_error("invalid score projection");
            double du = p[4].get<double>() - pixel.x, dv = p[5].get<double>() - pixel.y;
            ss += du * du + dv * dv;
            ++count;
        }
    }
    return {{"score_ids", ids},
            {"score_points", count},
            {"rms_px", count ? J(std::sqrt(ss / count)) : J(nullptr)}};
}
} // namespace
J adjust(Installation &s, const Frames &support, const Frames &score, const mono::Camera &k,
         const ImuChannel &imu, const Settings &cfg, bool held, mono::Job &job) {
    auto a = support.front().time, b = support.back().time;
    if (!score.empty()) {
        a = std::min(a, score.front().time);
        b = std::max(b, score.back().time);
    }
    auto start = addNs(a, cfg.lo), end = addNs(b, cfg.hi);
    if (start < imu.rows.front().time || end > imu.rows.back().time)
        throw std::invalid_argument("IMU support unavailable");
    Spline curve({start, cfg.step, int(subtractNs(end, start) / cfg.step) + 4});
    interpolate(curve, s, support);
    Bias bg(start, end, cfg.biasStep, s.bg), ba(start, end, cfg.biasStep, s.ba);
    ceres::Problem problem;
    registerSpline(problem, curve);
    registerGravity(problem, s.gravity);
    problem.AddParameterBlock(s.ic.coeffs().data(), 4, new ceres::EigenQuaternionManifold);
    problem.AddParameterBlock(s.lever.data(), 3);
    problem.AddParameterBlock(&s.shift, 1);
    if (!cfg.fixed) {
        problem.SetParameterLowerBound(&s.shift, 0, cfg.lo * 1.e-9);
        problem.SetParameterUpperBound(&s.shift, 0, cfg.hi * 1.e-9);
    }
    bg.connect(problem, cfg.gyro);
    ba.connect(problem, cfg.acc);
    std::vector<Block> blocks;
    J ids = J::array();
    for (auto &f : support) {
        addView(f, curve, cfg, k, s, problem, blocks);
        ids.push_back(f.id);
    }
    for (auto &extra : s.others) {
        if (extra.train.empty())
            continue;
        auto &selected = held ? extra.held : extra.train;
        if (selected.empty())
            continue;
        if (!extra.shared) {
            problem.AddParameterBlock(&extra.shift, 1);
            problem.SetParameterLowerBound(&extra.shift, 0, extra.lo * 1.e-9);
            problem.SetParameterUpperBound(&extra.shift, 0, extra.hi * 1.e-9);
            problem.SetParameterBlockConstant(&extra.shift);
        }
        for (auto &f : selected)
            addView(f, curve, cfg, k, s, problem, blocks);
    }
    double dt = imu.info.at("median_ns").get<double>() * 1.e-9;
    auto sg = cfg.gyro.sigma(dt), sa = cfg.acc.sigma(dt);
    size_t measured = 0;
    for (auto &r : imu.rows) {
        if (r.time < start || r.time > end)
            continue;
        auto g = ImuFactor{{}, vector3(r.gyro), sg, 0, false}.add(problem, curve, bg, r.time, nullptr,
                                                                  cfg.angular);
        auto acc = ImuFactor{{}, vector3(r.accel), sa, 0, true}.add(problem, curve, ba, r.time, &s.gravity,
                                                                    cfg.force);
        blocks.push_back({g, "gyro", sg});
        blocks.push_back({acc, "accel", sa});
        measured++;
    }
    if (!measured)
        throw std::invalid_argument("no inertial factors");
    J stages = J::array();

    auto run = [&](std::string label, int iterations) {
        job.check(label);
        auto summary = minimize(problem, iterations, job);
        if (!cfg.fixed && std::min(s.shift - cfg.lo * 1.e-9, cfg.hi * 1.e-9 - s.shift) < 1.e-6)
            summary["status"] = "at_bound";
        summary["stage"] = label;
        stages.push_back(std::move(summary));
    };
    for (auto p : {s.ic.coeffs().data(), s.lever.data(), s.gravity.data(), &s.shift})
        problem.SetParameterBlockConstant(p);
    if (held)
        run("holdout_support", cfg.iterations);
    else {
        for (auto bias : {&bg, &ba})
            for (auto &v : bias->nodes)
                problem.SetParameterBlockConstant(v.data());
        run("trajectory", 5);
        for (auto bias : {&bg, &ba})
            for (auto &v : bias->nodes)
                problem.SetParameterBlockVariable(v.data());
        for (auto p : {s.ic.coeffs().data(), s.lever.data(), s.gravity.data()})
            problem.SetParameterBlockVariable(p);
        run("spatial", cfg.iterations);
        bool independent = false;
        for (auto &extra : s.others)
            if (!extra.shared && !extra.train.empty()) {
                independent = true;
                problem.SetParameterBlockVariable(&extra.shift);
            }
        if (!cfg.fixed || independent) {
            if (!cfg.fixed)
                problem.SetParameterBlockVariable(&s.shift);
            run("time", cfg.iterations);
        }
    }
    J result = scoreFrames(score, curve, k, s);
    result.update(J{{"support_ids", ids},
                    {"first_ns", start},
                    {"last_ns", end},
                    {"step_ns", cfg.step},
                    {"bias_step_ns", cfg.biasStep},
                    {"status", stages.back().at("status")},
                    {"stages", stages},
                    {"metrics", stats(problem, blocks)}});
    for (auto &extra : s.others) {
        if (extra.train.empty())
            continue;
        auto &selected = held ? extra.held : extra.train;
        if (selected.empty())
            continue;
        J detail = scoreFrames(held ? extra.score : Frames{}, curve, extra.k, s);
        for (auto &f : selected)
            detail["support_ids"].push_back(f.id);
        detail["first_ns"] = selected.front().time;
        detail["last_ns"] = selected.back().time;
        if (!extra.shared && std::min(extra.shift - extra.lo * 1.e-9, extra.hi * 1.e-9 - extra.shift) < 1.e-6)
            result["status"] = "at_bound";
        result["additional"][extra.id] = std::move(detail);
    }
    Vec3 mean = Vec3::Zero();
    for (int i = 0; i < curve.grid.controls; i++) {
        auto &q = curve.q[i];
        result["controls"].push_back({{"p", xyz(curve.p[i])}, {"q_xyzw", {q.x(), q.y(), q.z(), q.w()}}});
        mean += curve.p[i];
    }
    mean /= curve.grid.controls;
    double scatter = 0;
    for (auto &p : curve.p)
        scatter += (p - mean).squaredNorm();
    result["position_spread_m"] = std::sqrt(scatter / curve.grid.controls);
    s.bg.setZero();
    s.ba.setZero();
    for (size_t i = 0; i < bg.nodes.size(); i++) {
        result["bias"].push_back({{"gyro", xyz(bg.nodes[i])}, {"accel", xyz(ba.nodes[i])}});
        s.bg += bg.nodes[i];
        s.ba += ba.nodes[i];
    }
    s.bg /= bg.nodes.size();
    s.ba /= ba.nodes.size();
    return result;
}
} // namespace studio::vi
