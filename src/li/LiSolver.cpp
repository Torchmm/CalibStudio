#include "LiSolver.hpp"
#include "validation/LiChecks.hpp"
#include "validation/Observability.hpp"
#include "PointPlaneFactor.hpp"
#include "trajectory/SparseSolve.hpp"
#include "vi/ViState.hpp"
#include "time/Diagnostics.hpp"
#include "core/CalibrationService.hpp"
#include <random>
namespace studio::li {
using rig::require;
using vi::vector3;
using vi::xyz;
namespace {
struct Parameters {
    Quatd q;
    Vec3 t, gravity;
    double shift;
    Pose mount() const {
        auto a = logSO3(q);
        return {{a.x(), a.y(), a.z()}, {t.x(), t.y(), t.z()}};
    }
    Ns offset() const { return std::llround(shift * 1.e9); }
};
struct Samples {
    vector<Scan> raw;
    std::set<int> a, b, train, hold;
    Sweeps world;
    int context = 4;
    void transform(const Spline &curve, const Parameters &state, Job &job, bool includeHeld) {
        world.clear();
        world.resize(raw.size());
        for (int i = 0; i < int(raw.size()); i++)
            if (includeHeld || train.count(i))
                world[i] = deskew(raw[i], curve, state.mount(), state.offset(), job);
    }
    vector<Link> training(Job &job) const {
        auto first = associate(world, a, b, job, context), second = associate(world, b, a, job, context);
        first.insert(first.end(), std::make_move_iterator(second.begin()),
                     std::make_move_iterator(second.end()));
        return first;
    }
};
vector<Link> stratify(const Samples &s, const vector<Link> &links, int cap) {
    // Spread constraints across surface directions, ranges, scan octants and firing times.
    using Key = std::array<int, 5>;
    std::map<int, std::map<Key, vector<size_t>>> buckets;
    for (size_t i = 0; i < links.size(); i++) {
        auto &l = links[i];
        auto &p = s.world[l.scan][l.point].raw;
        auto n = l.normal;
        int dir = 0;
        for (int k = 1; k < 3; k++)
            if (abs(n[k]) > abs(n[dir]))
                dir = k;
        int sector = int(floor((atan2(p.xyz[1], p.xyz[0]) + CV_PI) * 4 / CV_PI));
        int time = int(subtractNs(*p.time, s.raw[l.scan].stamp) / 10000000);
        buckets[l.scan][{dir, sector, time, int(norm(p.xyz) / 5), p.xyz[2] > 0}].push_back(i);
    }
    std::mt19937 rng(7357);
    vector<Link> out;
    for (auto &[id, parts] : buckets) {
        vector<vector<size_t> *> bins;
        for (auto &[key, v] : parts) {
            std::shuffle(v.begin(), v.end(), rng);
            bins.push_back(&v);
        }
        std::shuffle(bins.begin(), bins.end(), rng);
        int left = cap;
        while (left > 0) {
            int before = left;
            for (auto bin : bins)
                if (!bin->empty()) {
                    out.push_back(links[bin->back()]);
                    bin->pop_back();
                    if (--left == 0)
                        break;
                }
            if (before == left)
                break;
        }
    }
    return out;
}
// For joint fits, let repeated observations of the same plane constrain the plane
// itself. Treating every estimated surfel as known suppresses lever-arm updates.
struct Patch {
    Vec3 normal = Vec3::Zero();
    double distance = 0;
    std::set<int> scans;
    int count = 0;
};
struct PlaneGroups {
    std::map<std::array<int, 4>, Patch> patches;
    vector<Patch *> labels;
    int active = 0;
    PlaneGroups(ceres::Problem &problem, const vector<Link> &links, bool enabled) {
        if (!enabled)
            return;
        for (auto &l : links) {
            Vec3 n = vector3(l.normal);
            int k = 0;
            for (int i = 1; i < 3; i++)
                if (std::abs(n[i]) > std::abs(n[k]))
                    k = i;
            if (n[k] < 0)
                n = -n;
            double h = n.dot(vector3(l.center));
            auto bin = [](double x) { return int(std::lround(x)); };
            auto &p = patches[{bin(8 * n.x()), bin(8 * n.y()), bin(8 * n.z()), bin(5 * h)}];
            p.normal += n;
            p.distance += h;
            p.count++;
            p.scans.insert(l.scan);
            labels.push_back(&p);
        }
        for (auto &[key, p] : patches)
            if (p.scans.size() >= 8 && p.count >= 24) {
                p.normal.normalize();
                p.distance /= p.count;
                problem.AddParameterBlock(p.normal.data(), 3, new ceres::SphereManifold<3>);
                problem.AddParameterBlock(&p.distance, 1);
                active++;
            }
    }
};
// Compare outer-loop candidates on the same final associations. Local plane
// variables are rebuilt, so the saved state only includes persistent blocks.
struct Snapshot {
    int pass;
    std::map<double *, vector<double>> values;
    Snapshot(int number, ceres::Problem &problem, PlaneGroups &planes) : pass(number) {
        std::set<double *> local;
        for (auto &[key, p] : planes.patches) {
            local.insert(p.normal.data());
            local.insert(&p.distance);
        }
        vector<double *> all;
        problem.GetParameterBlocks(&all);
        for (auto p : all)
            if (!local.count(p))
                values.emplace(p, vector<double>(p, p + problem.ParameterBlockSize(p)));
    }
    void restore(ceres::Problem &problem) const {
        for (auto &[x, v] : values) {
            require(problem.HasParameterBlock(x) && problem.ParameterBlockSize(x) == v.size(),
                    "changed snapshot layout");
            std::copy(v.begin(), v.end(), x);
        }
    }
};
J series(const Spline &s) {
    J nodes = J::array();
    for (int i = 0; i < s.grid.controls; i++) {
        auto &q = s.q[i];
        nodes.push_back({{"p", xyz(s.p[i])}, {"xyzw", {q.x(), q.y(), q.z(), q.w()}}});
    }
    return {{"start_ns", s.grid.start}, {"step_ns", s.grid.step}, {"knots", std::move(nodes)}};
}
J biases(const Bias &bg, const Bias &ba) {
    J result = J::array();
    for (size_t j = 0; j < bg.nodes.size(); j++)
        result.push_back({{"stamp_ns", addNs(bg.first, Ns(j) * bg.step)},
                          {"gyro_rad_s", xyz(bg.nodes[j])},
                          {"accel_m_s2", xyz(ba.nodes[j])}});
    return result;
}
} // namespace
J solve(const J &initial, const fs::path &base, Job &job, Extension *extension) {
    require(initial.at("task") == "li_seed" && initial.at("usable") == true,
            "need supported LiDAR-IMU initialization");
    auto &cfg = initial.at("request");
    auto opt = cfg.value("optimization", J::object());
    auto imuData = analyzeChannels(cfg, base, job);
    auto &imu = imuData.streams.at(0);
    require(initial.at("imu_digest") == imu.info.at("sha256") &&
                initial.at("index_digest") ==
                    bytes(base / fs::u8path(cfg.at("cloud").get<string>()) / "cloud.sha256"),
            "LI sources changed");
    auto raw = readScans(cfg, base, job, .09);
    auto withheld = cfg.value("holdout_ids", std::set<string>{});
    auto &odometry = initial.at("trajectory");
    Samples samples;
    if (extension)
        samples.context = std::clamp(opt.value("map_margin", 48), 4, 120);
    J used = J::array(), held = J::array();
    for (auto &item : odometry)
        require(!withheld.count(item.at("id")), "held-out scan leaked into initializer");
    for (size_t i = odometry.front().at("index"); i <= odometry.back().at("index").get<size_t>(); i++) {
        int k = int(samples.raw.size());
        auto &scan = raw.at(i);
        if (withheld.count(scan.id)) {
            samples.hold.insert(k);
            held.push_back(scan.id);
        } else {
            (samples.train.size() % 2 ? samples.b : samples.a).insert(k);
            samples.train.insert(k);
            used.push_back(scan.id);
        }
        samples.raw.push_back(std::move(scan));
    }
    require(samples.train.size() >= 50, "short training segment");
    Pose seedPose = rig::decode(initial.at("T_I_L"));
    bool fixed = opt.contains("fixed_ms");
    Parameters state{expSO3(Vec3(seedPose.a[0], seedPose.a[1], seedPose.a[2])), vector3(seedPose.t()),
                     vector3(initial.at("translation").at("gravity_m_s2")),
                     opt.value("fixed_ms", initial.at("delta_ms").get<double>()) * .001};
    int step = cfg.value("step_ms", 40), passes = opt.value("passes", 4),
        iterations = opt.value("iterations", 6), cap = opt.value("points_per_scan", 32);
    const bool inertial = !extension || extension->omit != "imu";
    const bool laserActive = !extension || extension->omit != "laser";
    require(!extension || passes >= 3, "joint fit needs at least three passes");
    double gyro = opt.value("gyro_sigma_rad_s", .025), force = opt.value("accel_sigma_m_s2", .25),
           laser = opt.value("point_sigma_m", .025);
    double rwG = opt.value("gyro_walk", .0005), rwA = opt.value("accel_walk", .005);
    require(gyro > 0 && force > 0 && laser > 0 && rwG > 0 && rwA > 0 && passes >= 2 && passes <= 20 &&
                iterations >= 1 && iterations <= 50 && cap >= 8 && cap <= 1000 && std::abs(state.shift) < 2,
            "invalid LI settings");
    Ns span = fixed ? 0 : Ns(opt.value("search_ms", 10)) * 1000000;
    require(span >= 0 && span <= 80000000 && (fixed || span > 0), "invalid LI time bounds");
    Ns lo = state.offset() - span, hi = state.offset() + span;
    auto path = curveFromSeed(initial, seedPose, state.offset(), step);
    Ns first = samples.raw.front().stamp, last = samples.raw.back().stamp;
    for (auto &s : samples.raw)
        for (auto &p : s.points) {
            require(bool(p.time), "missing original point time");
            first = std::min(first, *p.time);
            last = std::max(last, *p.time);
        }
    first = addNs(first, lo);
    last = addNs(last, hi);
    // Include inertial observations through the first and last firing intervals. Controls
    // with negligible support can otherwise move arbitrarily far on a few boundary rays.
    first = std::max(imu.rows.front().time, addNs(first, -path.grid.step));
    last = std::min(imu.rows.back().time, addNs(last, path.grid.step));
    vector<double> mass(path.grid.controls);
    for (auto &r : imu.rows)
        if (r.time >= first && r.time <= last) {
            auto w = path.grid.support(r.time);
            require(bool(w), "IMU outside LI support");
            Basis<double> basis(w->u(0., 0), w->seconds());
            for (int j = 0; j < 4; j++)
                mass[w->first + j] += basis.b[j];
        }
    J frozen = J::array();
    for (int i = 0; i < path.grid.controls; i++)
        if (mass[i] < 1e-8)
            frozen.push_back(i);
    Bias bg(first, last, 1000000000, vector3(initial.at("rotation").at("gyro_bias_rad_s")));
    Bias ba(first, last, 1000000000, vector3(initial.at("translation").at("accelerometer_bias")));
    J history = J::array(), info, diagnostic;
    vector<Snapshot> candidates;
    int measured = 0;
    auto c = [](double value) { return Vec3::Constant(value); };
    for (int pass = 0; pass < passes; pass++) {
        job.check("更新局部平面 " + std::to_string(pass + 1));
        samples.transform(path, state, job, false);
        auto links = samples.training(job);
        auto selection = stratify(samples, links, cap);
        require(selection.size() >= 300, "insufficient independent plane support");
        ceres::Problem problem;
        registerSpline(problem, path);
        for (auto &j : frozen) {
            auto i = j.get<int>();
            problem.SetParameterBlockConstant(path.q[i].coeffs().data());
            problem.SetParameterBlockConstant(path.p[i].data());
        }
        if (extension)
            extension->factors.clear();
        if (inertial)
            registerGravity(problem, state.gravity);
        problem.AddParameterBlock(state.q.coeffs().data(), 4, new ceres::EigenQuaternionManifold);
        problem.AddParameterBlock(state.t.data(), 3);
        problem.AddParameterBlock(&state.shift, 1);
        if (pass == 0 || !laserActive) {
            problem.SetParameterBlockConstant(state.q.coeffs().data());
            problem.SetParameterBlockConstant(state.t.data());
        }
        if (!pass || fixed || !laserActive || (extension && pass < 2))
            problem.SetParameterBlockConstant(&state.shift);
        else {
            problem.SetParameterLowerBound(&state.shift, 0, lo * 1e-9);
            problem.SetParameterUpperBound(&state.shift, 0, hi * 1e-9);
        }
        measured = 0;
        if (inertial) {
            bg.connect(problem, {c(gyro), c(rwG)});
            ba.connect(problem, {c(force), c(rwA)});
            if (extension && !pass) {
                problem.SetParameterBlockConstant(state.gravity.data());
                for (auto bias : {&bg, &ba})
                    for (auto &v : bias->nodes)
                        problem.SetParameterBlockConstant(v.data());
            }
            for (auto &r : imu.rows) {
                if (r.time < first || r.time > last)
                    continue;
                auto gId = ImuFactor{{}, vector3(r.gyro), c(gyro), 0, false}.add(problem, path, bg, r.time,
                                                                                 nullptr, {3., 0});
                auto aId = ImuFactor{{}, vector3(r.accel), c(force), 0, true}.add(problem, path, ba, r.time,
                                                                                  &state.gravity, {3., 0});
                if (extension) {
                    extension->factors.push_back({gId, "gyro", r.time, measured});
                    extension->factors.push_back({aId, "accel", r.time, measured});
                }
                measured++;
            }
            require(measured >= 100, "insufficient inertial support");
        }
        if (!laserActive)
            selection.clear();
        PlaneGroups planes(problem, selection, extension && opt.value("shared_planes", true));
        J ids = J::array();
        for (auto &l : selection) {
            auto &p = samples.world[l.scan][l.point].raw;
            auto w = path.grid.support(*p.time, lo, hi);
            require(bool(w), "point lacks full time support");
            auto plane = planes.labels.empty() ? nullptr : planes.labels.at(ids.size());
            bool shared = plane && problem.HasParameterBlock(&plane->distance);
            auto f = new ceres::DynamicAutoDiffCostFunction<PointPlaneFactor, 8>(new PointPlaneFactor{
                *w, vector3(p.xyz), vector3(l.center), vector3(l.normal), hypot(laser, l.sigma), shared});
            auto x = path.blocks(*w);
            for (int j = 0; j < w->count; j++)
                f->AddParameterBlock(4);
            for (int j = 0; j < w->count; j++)
                f->AddParameterBlock(3);
            for (int n : {4, 3, 1})
                f->AddParameterBlock(n);
            f->SetNumResiduals(1);
            x.insert(x.end(), {state.q.coeffs().data(), state.t.data(), &state.shift});
            if (shared) {
                f->AddParameterBlock(3);
                f->AddParameterBlock(1);
                x.push_back(plane->normal.data());
                x.push_back(&plane->distance);
            }
            auto id = problem.AddResidualBlock(f, new ceres::HuberLoss(2.), x);
            if (extension)
                extension->factors.push_back({id, "laser", *p.time, int(ids.size())});
            ids.push_back({l.scan, p.index, *p.time});
        }
        if (extension)
            extension->attach(problem, path, pass, job);
        J scores = J::array();
        int startPass = pass - 1;
        if (extension && pass + 1 == passes && !candidates.empty()) {
            double best = std::numeric_limits<double>::infinity();
            ceres::Problem::EvaluateOptions options;
            options.num_threads = 4;
            for (auto &candidate : candidates) {
                job.check();
                candidate.restore(problem);
                double cost = 0;
                if (problem.Evaluate(options, &cost, nullptr, nullptr, nullptr) && std::isfinite(cost)) {
                    scores.push_back({candidate.pass, cost});
                    if (cost < best) {
                        best = cost;
                        startPass = candidate.pass;
                    }
                }
            }
            require(std::isfinite(best), "no stable joint snapshot");
            candidates.at(startPass).restore(problem);
        }
        auto summary = minimize(problem, iterations, job);
        if (extension) {
            if (pass + 1 < passes)
                candidates.emplace_back(pass, problem, planes);
            summary["start_pass"] = startPass;
            summary["snapshot_costs"] = std::move(scores);
        }
        if (extension && extension->join && pass + 1 == passes) {
            Extension::ParametersByName names = {
                {"R_I_L", state.q.coeffs().data()}, {"t_I_L", state.t.data()}, {"laser", &state.shift}};
            extension->identify(names);
            summary["global_fit"] = extension->join(problem, std::move(names));
            double cost = 0;
            require(problem.Evaluate({}, &cost, nullptr, nullptr, nullptr),
                    "invalid session after shared fit");
            summary["cost_after_global_fit"] = cost;
        }
        summary["pass"] = pass;
        if (extension)
            summary["shared_planes"] = planes.active;
        summary["initial_associations"] = summarize(links);
        summary["point_factors"] = selection.size();
        summary["inertial_pairs"] = measured;
        summary["T_I_L"] = rig::matrix(state.mount());
        summary["delta_ms"] = state.shift * 1000;
        if (extension)
            extension->evaluate(problem, path, summary, job);
        if (pass + 1 == passes) {
            summary["point_ids"] = std::move(ids);
            vector<double *> x{state.q.coeffs().data(), state.t.data()};
            vector<double> scales{CV_PI / 360, CV_PI / 360, CV_PI / 360, .01, .01, .01};
            if (!fixed) {
                x.push_back(&state.shift);
                scales.push_back(.001);
            }
            if (!laserActive) {
                x.clear();
                scales.clear();
            }
            if (extension)
                extension->interest(x, scales);
            if (!extension || !extension->omit.empty()) {
                info = information(problem, x, scales);
            } else {
                job.check("消除轨迹与地图，分析外参与时差");
                vector<ceres::ResidualBlockId> observations;
                for (auto &f : extension->factors)
                    if (f.role != "bias_walk")
                        observations.push_back(f.block);
                require(!observations.empty(), "no observations for spectrum");
                auto data = validation::marginal(problem, x, scales, observations);
                info = validation::marginal(problem, x, scales, {});
                Extension::ParametersByName names = {
                    {"R_I_L", state.q.coeffs().data()}, {"t_I_L", state.t.data()}, {"laser", &state.shift}};
                extension->identify(names);
                vector<string> labels, locked = {"camera_intrinsics", "gravity_norm"}, edges;
                if (cfg.contains("rig"))
                    locked.push_back("rig_geometry");
                for (auto &[key, p] : names) {
                    if (problem.IsParameterBlockConstant(p))
                        locked.push_back(key);
                    else if (problem.ParameterBlockSize(p) == 1 &&
                             std::min(*p - problem.GetParameterLowerBound(p, 0),
                                      problem.GetParameterUpperBound(p, 0) - *p) < 1.e-5)
                        edges.push_back(key);
                }
                for (auto p : x) {
                    auto it = std::find_if(names.begin(), names.end(),
                                           [&](auto &entry) { return entry.second == p; });
                    require(it != names.end(), "unnamed observable parameter");
                    if (problem.ParameterBlockTangentSize(p) == 3)
                        for (auto axis : {".x", ".y", ".z"})
                            labels.push_back(it->first + axis);
                    else
                        labels.push_back(it->first);
                }
                diagnostic = validation::diagnose(data, info, labels, J::object());
                vector<V> w, v, normals;
                for (auto &s : selection)
                    normals.push_back(s.normal);
                for (auto &row : imu.rows)
                    if (row.time >= first && row.time <= last) {
                        auto s = path.at(row.time);
                        if (s) {
                            w.emplace_back(s->omega.x(), s->omega.y(), s->omega.z());
                            v.emplace_back(s->v.x(), s->v.y(), s->v.z());
                        }
                    }
                auto scene = validation::excitation(w, v, normals);
                auto warnings = scene.at("warnings");
                if (data.at("rank") != data.at("dimension"))
                    warnings["rank"] = "检查弱方向，按提示补采后再求解";
                if (!data.at("high_correlations").empty())
                    warnings["correlation"] = "增加异向变速运动，分离强相关参数";
                if (diagnostic.at("prior_dependent") == true)
                    warnings["prior"] = "结果依赖偏置游走约束，核实噪声并补采静止段";
                if (!edges.empty())
                    warnings["boundary"] = "时差触边，检查时钟和搜索范围";
                diagnostic.update(J{{"locked", locked},
                                    {"boundary", edges},
                                    {"motion", scene},
                                    {"warnings", warnings},
                                    {"fixed_padding", frozen},
                                    {"prior_source", "bias random walk"},
                                    {"scale_units", "1 degree / 10 mm / 1 ms"},
                                    {"resampling", nullptr}});
            }
        }
        history.push_back(std::move(summary));
    }
    samples.transform(path, state, job, true);
    auto fit = samples.training(job);
    auto check = associate(samples.world, samples.hold, samples.train, job, samples.context);
    bool boundary = !fixed && (state.offset() - lo < 10000 || hi - state.offset() < 10000);
    bool weak = info.at("rank") != info.at("dimension") || fit.size() < 300 || boundary;
    J result = {{"task", "li_solve"},
                {"schema_version", 2},
                {"verified", false},
                {"usable", !weak},
                {"time_boundary", boundary},
                {"fixed_delta", fixed},
                {"request", cfg},
                {"seed_digest", digest(initial.dump())},
                {"T_I_L", rig::matrix(state.mount())},
                {"T_L_I", rig::matrix(rig::inverse(state.mount()))},
                {"delta_ms", state.shift * 1000},
                {"direction", "t_imu=t_lidar+delta"},
                {"information", info},
                {"fixed_padding_controls", frozen},
                {"gravity_m_s2", xyz(state.gravity)},
                {"iterations", std::move(history)},
                {"fit", summarize(fit)},
                {"holdout", summarize(check)},
                {"training_ids", used},
                {"holdout_ids", held},
                {"trajectory", series(path)},
                {"bias", biases(bg, ba)},
                {"imu_digest", initial.at("imu_digest")},
                {"index_digest", initial.at("index_digest")},
                {"noise",
                 {{"gyro_sigma_rad_s", gyro},
                  {"accel_sigma_m_s2", force},
                  {"point_sigma_m", laser},
                  {"gyro_walk", rwG},
                  {"accel_walk", rwA},
                  {"source", opt.value("noise_source", "nominal")}}}};
    result["review"] = review(samples.raw, samples.world, fit, check, samples.hold, imu, state.offset());
    checks(result);
    if (extension)
        result["additional_sensors"] = extension->report(path, job);
    if (!diagnostic.is_null()) {
        if (!diagnostic.at("warnings").empty())
            result["usable"] = false;
        result["observability"] = std::move(diagnostic);
    }
    return result;
}
} // namespace studio::li
