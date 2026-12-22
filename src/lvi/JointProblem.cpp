#include "JointProblem.hpp"
#include "core/CalibrationService.hpp"
namespace studio::lvi {
using rig::require;
JointProblem::JointProblem(const J &init) : seed(init) {
    if (seed.contains("landmarks"))
        for (auto &p : seed.at("landmarks"))
            landmarks.emplace(p.at("id").get<int>(), vi::vector3(p.at("xyz")));
    auto &cfg = seed.at("visual").at("request");
    omit = cfg.value("omit", "");
    require(omit.empty() || omit == "laser" || omit == "camera" || omit == "imu", "invalid ablation");
    auto o = cfg.value("optimization", J::object());
    passes = o.value("passes", 4);
    auto p = rig::decode(seed.at("T_I_C"));
    k = loadCamera(cfg.at("camera").at("profile"));
    ic = expSO3(Vec3(p.a[0], p.a[1], p.a[2]));
    t = vi::vector3(p.t());
    sigma = o.value("sigma_px", .35);
    fixed = o.contains("camera_fixed_ms");
    shift = o.value("camera_fixed_ms", seed.at("camera_ms").get<double>()) * .001;
    double bound = o.value("camera_search_ms", 6.);
    require(std::abs(shift) < 2 && sigma > 0 && bound > 0 && bound <= 80, "invalid camera shift or noise");
    Ns pad = fixed ? 0 : std::llround(bound * 1e6);
    lo = std::llround(shift * 1.e9) - pad;
    hi = std::llround(shift * 1.e9) + pad;
    train = seed.at("alignment").at("camera_ids").get<std::set<int>>();
    held = seed.at("alignment").at("held_camera_ids").get<std::set<int>>();
    prepareMembers();
}
Pose JointProblem::mount() const {
    auto a = logSO3(ic);
    return {{a.x(), a.y(), a.z()}, {t.x(), t.y(), t.z()}};
}
void JointProblem::attach(ceres::Problem &problem, Spline &path, int pass, Job &job) {
    if (omit == "camera")
        return;
    problem.AddParameterBlock(ic.coeffs().data(), 4, new ceres::EigenQuaternionManifold);
    problem.AddParameterBlock(t.data(), 3);
    problem.AddParameterBlock(&shift, 1);
    if (!pass) {
        problem.SetParameterBlockConstant(ic.coeffs().data());
        problem.SetParameterBlockConstant(t.data());
    }
    if (fixed || pass < 2)
        problem.SetParameterBlockConstant(&shift);
    else {
        problem.SetParameterLowerBound(&shift, 0, lo * 1e-9);
        problem.SetParameterUpperBound(&shift, 0, hi * 1e-9);
    }
    if (!landmarks.empty())
        return attachTracks(problem, path, pass, job);
    int active = 0;
    for (auto &f : seed.at("visual").at("timing").at("frames")) {
        job.check();
        int id = f.at("sequence");
        if (!train.count(id))
            continue;
        Ns time = f.at("time_ns");
        auto w = path.grid.support(time, lo, hi);
        require(bool(w), "exposure outside joint spline");
        vi::CameraSplineFactor factor{*w, k, {}, sigma};
        auto state = path.at(addNs(time, std::llround(shift * 1e9)));
        require(bool(state), "joint camera lacks motion support");
        for (auto &v : f.at("observations")) {
            Vec3 x(v.at(1).get<double>(), v.at(2).get<double>(), v.at(3).get<double>());
            Vec3 local = ic.conjugate() * (state->q.conjugate() * (x - state->p) - t);
            P pixel;
            if (!k.project({local.x(), local.y(), local.z()}, pixel))
                continue;
            double u = v.at(4), y = v.at(5);
            if (pass >= 2 && hypot(u - pixel.x, y - pixel.y) > std::max(4., sigma * 10))
                continue;
            factor.points.push_back({x, u, y});
        }
        int count = int(factor.points.size());
        if (count < 8)
            continue;
        auto *cost = new ceres::DynamicAutoDiffCostFunction<vi::CameraSplineFactor, 8>(
            new vi::CameraSplineFactor(std::move(factor)));
        auto x = path.blocks(*w);
        for (int j = 0; j < w->count; j++)
            cost->AddParameterBlock(4);
        for (int j = 0; j < w->count; j++)
            cost->AddParameterBlock(3);
        x.insert(x.end(), {ic.coeffs().data(), t.data(), &shift});
        for (int n : {4, 3, 1})
            cost->AddParameterBlock(n);
        cost->SetNumResiduals(2 * count);
        auto block = problem.AddResidualBlock(cost, new ceres::HuberLoss(2. * sqrt(double(count))), x);
        factors.push_back({block, "camera", time, id});
        active++;
    }
    addMembers(problem, path, pass, job);
    require(active >= 24 && active * 4 >= train.size() * 3, "lost joint visual support");
}
void JointProblem::interest(vector<double *> &x, vector<double> &scales) {
    if (omit == "camera")
        return;
    x.insert(x.end(), {ic.coeffs().data(), t.data()});
    scales.insert(scales.end(), {CV_PI / 360, CV_PI / 360, CV_PI / 360, .01, .01, .01});
    if (!fixed) {
        x.push_back(&shift);
        scales.push_back(.001);
    }
    for (auto &m : members)
        if (!m.train.empty() && !m.shared) {
            x.push_back(&m.shift);
            scales.push_back(.001);
        }
}
J JointProblem::pixelErrors(const Spline &path, const std::set<int> &ids) const {
    J used = J::array(), errors = J::array();
    int count = 0, rejected = 0;
    double ss = 0;
    for (auto &f : seed.at("visual").at("timing").at("frames")) {
        int id = f.at("sequence");
        if (!ids.count(id))
            continue;
        auto s = path.at(addNs(f.at("time_ns"), std::llround(shift * 1.e9)));
        require(bool(s), "no scoring support");
        int n = 0;
        double sum = 0;
        for (auto &v : f.at("observations")) {
            Vec3 x(v.at(1).get<double>(), v.at(2).get<double>(), v.at(3).get<double>());
            if (!landmarks.empty())
                x = landmarks.at(v.at(0).get<int>());
            Vec3 local = ic.conjugate() * (s->q.conjugate() * (x - s->p) - t);
            P pixel;
            if (!k.project({local.x(), local.y(), local.z()}, pixel)) {
                rejected++;
                continue;
            }
            double du = v.at(4).get<double>() - pixel.x, dv = v.at(5).get<double>() - pixel.y;
            sum += du * du + dv * dv;
            n++;
        }
        if (n) {
            used.push_back(id);
            errors.push_back({id, n, sqrt(sum / n)});
        }
        count += n;
        ss += sum;
    }
    return {{"ids", used},
            {"count", count},
            {"invalid", rejected},
            {"rms_px", count ? J(sqrt(ss / count)) : J(nullptr)},
            {"frames", errors}};
}
J JointProblem::report(const Spline &path, Job &job) {
    job.check();
    auto c = std::llround(shift * 1.e9);
    J result = {{"T_I_C", rig::matrix(mount())},
                {"camera_ms", shift * 1000},
                {"camera_fixed", fixed},
                {"camera_boundary", !fixed && (c - lo < 10000 || hi - c < 10000)},
                {"graph", std::move(graph)},
                {"visual_fit", pixelErrors(path, train)},
                {"visual_holdout", pixelErrors(path, held)}};
    if (!landmarks.empty())
        for (auto &[id, x] : landmarks)
            result["landmarks"].push_back({{"id", id}, {"xyz", vi::xyz(x)}});
    result.update(memberReport(path, result));
    return result;
}
} // namespace studio::lvi
#include "TrackFactor.hpp"
namespace studio::lvi {
void JointProblem::attachTracks(ceres::Problem &problem, Spline &path, int pass, Job &job) {
    // Anchor the arbitrary world pose. Metric scale comes from ranges and specific force.
    auto anchor = path.grid.support(seed.at("alignment").at("first_ns"));
    rig::require(bool(anchor), "missing natural reference");
    int j = anchor->first + 1;
    problem.SetParameterBlockConstant(path.q[j].coeffs().data());
    problem.SetParameterBlockConstant(path.p[j].data());
    for (auto &[id, x] : landmarks)
        problem.AddParameterBlock(x.data(), 3);
    int frames = 0, used = 0;
    for (auto &f : seed.at("visual").at("timing").at("frames")) {
        job.check();
        int id = f.at("sequence");
        if (!train.count(id))
            continue;
        Ns time = f.at("time_ns");
        auto w = path.grid.support(time, lo, hi);
        auto s = path.at(addNs(time, std::llround(shift * 1.e9)));
        rig::require(w && s, "feature outside trajectory support");
        int count = 0;
        for (auto &v : f.at("observations")) {
            auto &x = landmarks.at(v.at(0).get<int>());
            auto u = v.at(4).get<double>(), y = v.at(5).get<double>();
            Vec3 local = ic.conjugate() * (s->q.conjugate() * (x - s->p) - t);
            P pixel;
            if (!k.project({local.x(), local.y(), local.z()}, pixel))
                continue;
            if (pass >= 2 && hypot(u - pixel.x, y - pixel.y) > std::max(4., 8 * sigma))
                continue;
            auto cost =
                new ceres::DynamicAutoDiffCostFunction<TrackFactor, 8>(new TrackFactor{*w, k, u, y, sigma});
            auto p = path.blocks(*w);
            for (int i = 0; i < w->count; i++)
                cost->AddParameterBlock(4);
            for (int i = 0; i < w->count; i++)
                cost->AddParameterBlock(3);
            p.insert(p.end(), {ic.coeffs().data(), t.data(), &shift, x.data()});
            for (int n : {4, 3, 1, 3})
                cost->AddParameterBlock(n);
            cost->SetNumResiduals(2);
            auto block = problem.AddResidualBlock(cost, new ceres::HuberLoss(2.), p);
            factors.push_back({block, "camera", time, id});
            count++;
        }
        used += count;
        if (count >= 5)
            frames++;
    }
    rig::require(frames >= 24 && used >= 200, "lost natural feature support");
}
} // namespace studio::lvi
