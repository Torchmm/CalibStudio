#include "PairSolver.hpp"
#include "core/CalibrationService.hpp"
#include "io/PublishDirectory.hpp"
#include <ceres/ceres.h>
#include <ceres/rotation.h>
#include <algorithm>
#include <optional>
namespace studio {
using namespace mono;
namespace {
void require(bool ok, const string &message) {
    if (!ok)
        throw std::invalid_argument(message);
}
V logRotation(const R &rotation) {
    V axis;
    cv::Rodrigues(rotation, axis);
    return axis;
}
Pose compose(const Pose &a, const Pose &b) {
    return {logRotation(a.rot() * b.rot()), a.rot() * b.t() + a.t()};
}
Pose inverse(const Pose &a) {
    R r = a.rot().t();
    return {logRotation(r), -(r * a.t())};
}
J matrix(const Pose &p) {
    auto r = p.rot();
    auto t = p.t();
    J rows = J::array();
    for (int i = 0; i < 3; i++)
        rows.push_back({r(i, 0), r(i, 1), r(i, 2), t[i]});
    rows.push_back({0, 0, 0, 1});
    return rows;
}
Pose decode(const J &m) {
    R r;
    V t;
    for (int i = 0; i < 3; ++i) {
        for (int j = 0; j < 3; ++j)
            r(i, j) = m.at(i).at(j);
        t[i] = m.at(i).at(3);
    }
    require(norm(r * r.t() - R::eye()) < 1e-8 && cv::determinant(r) > 0 && std::isfinite(norm(t)),
            "invalid transform");
    return {logRotation(r), t};
}
double quantile(vector<double> v, double fraction) {
    std::sort(v.begin(), v.end());
    double idx = fraction * (v.size() - 1);
    size_t i = size_t(idx);
    return v[i] + (idx - i) * (v[size_t(std::ceil(idx))] - v[i]);
}
struct Observation {
    View view;
    std::optional<Pose> pose;
    double rms = 0;
    bool flipped = false;
};
struct Group {
    string id;
    Observation sides[2];
    Pose board, relative;
    double weight = 1;
};
Observation readObservation(const J &o, const J &target, bool review, const Camera &k) {
    Observation obs;
    auto &v = obs.view;
    v.id = o.at("frame_id");
    if (!review && (!o.contains("target_check") || o.at("target_check").at("usable_for_rig") != true ||
                    o.at("pose_frame") != "T_camera_board"))
        return obs;
    if (!o.at("selected").is_null() && (review || o.at("usable_for_rig") == true)) {
        auto &candidate = o.at("candidates").at(o.at("selected").get<size_t>());
        obs.pose = decode(candidate.at("matrix"));
        obs.rms = candidate.at("rms_px");
    }
    std::set<int> ids;
    for (auto &p : o.at("points")) {
        auto &x = p.at("xyz_m"), &uv = p.at("uv");
        int id = p.at("id");
        require(ids.insert(id).second, "duplicate board point");
        v.p.emplace_back(uv.at(0).get<double>(), uv.at(1).get<double>());
        v.x.emplace_back(x.at(0).get<double>(), x.at(1).get<double>(), x.at(2).get<double>());
        v.ids.push_back(id);
    }
    if (v.p.size() < 6)
        return {};
    if (review) {
        // Only for an unmarked rectangular grid in a roughly parallel, upright public photo pair.
        // Establish each image's ordering independently, before any prediction.
        int cols = target.at("cols"), rows = target.at("rows");
        if (cols == rows || int(v.p.size()) != cols * rows)
            return {};
        for (int i = 0; i < rows * cols; i++)
            require(v.ids[i] == i, "unordered grid");
        auto dx = v.p[cols - 1] - v.p.front(), dy = v.p[(rows - 1) * cols] - v.p.front();
        if (std::abs(dx.x) <= std::abs(dx.y) || dx.x * dy.y <= 0)
            return {};
        if (dx.x < 0) {
            obs.flipped = true;
            std::reverse(v.p.begin(), v.p.end());
            if (obs.pose) {
                auto sum = v.x.front() + v.x.back();
                obs.pose = compose(*obs.pose, Pose({0, 0, CV_PI}, {sum[0], sum[1], 0}));
            }
        }
    }
    for (auto p : v.p) {
        V ray;
        if (!k.ray(p, ray))
            return {};
    }
    return obs;
}
struct PixelCost {
    Camera k;
    V point;
    P uv;
    bool second;
    template <class T> bool operator()(const T *board, const T *relative, T *e) const {
        T x[3] = {T(point[0]), T(point[1]), T(point[2])}, a[3], b[3], c[9];
        for (int i = 0; i < 9; i++)
            c[i] = T(k.a[i]);
        ceres::AngleAxisRotatePoint(board, x, a);
        for (int i = 0; i < 3; i++)
            a[i] += board[i + 3];
        if (second) {
            ceres::AngleAxisRotatePoint(relative, a, b);
            for (int i = 0; i < 3; i++)
                b[i] += relative[i + 3];
        }
        if (!proj(k.m, c, second ? b : a, e))
            return false;
        e[0] -= uv.x;
        e[1] -= uv.y;
        return true;
    }
};
struct Stop : ceres::IterationCallback {
    Job &job;
    explicit Stop(Job &j) : job(j) {}
    ceres::CallbackReturnType operator()(const ceres::IterationSummary &) override {
        return job.cancel ? ceres::SOLVER_ABORT : ceres::SOLVER_CONTINUE;
    }
};
// Iterate a weighted geometric median on translation and in the tangent space of SO(3).
Pose center(const vector<Group> &groups) {
    auto r = groups.front().relative.rot();
    V t{};
    for (auto &g : groups)
        t += g.relative.t() / double(groups.size());
    for (int it = 0; it < 60; ++it) {
        V dr{}, dt{};
        double wr = 0, wt = 0;
        for (auto &g : groups) {
            V a = logRotation(g.relative.rot() * r.t()), b = g.relative.t() - t;
            double u = g.weight / std::max(1e-6, norm(a)), v = g.weight / std::max(1e-7, norm(b));
            dr += a * u;
            dt += b * v;
            wr += u;
            wt += v;
        }
        dr /= wr;
        dt /= wt;
        r = Pose(dr, {}).rot() * r;
        t += dt;
        if (norm(dr) + norm(dt) < 1e-10)
            break;
    }
    return {logRotation(r), t};
}
Pose optimize(vector<Group> &groups, const Camera *cameras, J &result, Job &job) {
    require(groups.size() >= 3, "need three resolved fit groups");
    auto initial = center(groups);
    vector<double> angles, distances;
    for (auto &g : groups) {
        angles.push_back(norm(logRotation(g.relative.rot() * initial.rot().t())));
        distances.push_back(norm(g.relative.t() - initial.t()));
    }
    double rotationLimit = std::min(.25, std::max(.02, 5 * quantile(angles, .5)));
    double distanceLimit = std::max(.005, 5 * quantile(distances, .5));
    vector<Group> accepted;
    for (size_t i = 0; i < groups.size(); i++) {
        auto &g = groups[i];
        bool keep = angles[i] <= rotationLimit && distances[i] <= distanceLimit;
        result["initialization"].push_back({{"group_id", g.id},
                                            {"rotation_error_rad", angles[i]},
                                            {"translation_error_m", distances[i]},
                                            {"weight", g.weight},
                                            {"accepted", keep}});
        if (keep)
            accepted.push_back(std::move(g));
        else
            result["excluded"].push_back({{"group_id", g.id}, {"reason", "inconsistent_relative_pose"}});
    }
    require(accepted.size() >= 3 && accepted.size() * 2 > groups.size(),
            "insufficient consistent board poses");
    groups = std::move(accepted);
    Pose relative = center(groups);
    result["initial_matrix"] = matrix(relative);
    ceres::Problem problem;
    double spread = 0;
    for (auto &g : groups) {
        job.check();
        spread = std::max(spread, norm(g.board.rot() - groups.front().board.rot()));
        for (int side = 0; side < 2; side++) {
            auto &v = g.sides[side].view;
            for (size_t j = 0; j < v.p.size(); j++) {
                auto cost = new ceres::AutoDiffCostFunction<PixelCost, 2, 6, 6>(
                    new PixelCost{cameras[side], v.x[j], v.p[j], side == 1});
                problem.AddResidualBlock(cost, new ceres::HuberLoss(1.5), g.board.a.data(),
                                         relative.a.data());
            }
        }
    }
    require(spread > 1e-3, "insufficient variation in board poses");
    ceres::Solver::Options options;
    options.linear_solver_type = ceres::DENSE_SCHUR;
    options.max_num_iterations = 100;
    options.function_tolerance = 1e-12;
    Stop stop(job);
    options.callbacks.push_back(&stop);
    ceres::Solver::Summary summary;
    ceres::Solve(options, &problem, &summary);
    job.check();
    require(summary.termination_type == ceres::CONVERGENCE && summary.IsSolutionUsable(),
            summary.BriefReport());
    require(norm(relative.t()) > 1e-8, "zero baseline");
    result["solver"] = {{"initial_cost", summary.initial_cost},
                        {"final_cost", summary.final_cost},
                        {"iterations", summary.iterations.size()},
                        {"huber_px", 1.5},
                        {"intrinsics_locked", true}};
    return relative;
}
double evaluate(const View &v, const Pose &pose, const Camera &camera, vector<double> &errors,
                J *pixels = nullptr) {
    double ss = 0;
    auto r = pose.rot();
    for (size_t i = 0; i < v.p.size(); i++) {
        V x = r * v.x[i] + pose.t(), ray;
        P uv;
        require(camera.project(x, uv) && camera.ray(v.p[i], ray) && x.dot(ray) > 0,
                "invalid projection: " + v.id);
        double error = norm(uv - v.p[i]);
        if (pixels)
            pixels->push_back(
                {{"id", v.ids[i]}, {"observed", {v.p[i].x, v.p[i].y}}, {"predicted", {uv.x, uv.y}}});
        errors.push_back(error);
        ss += error * error;
    }
    return std::sqrt(ss / v.p.size());
}
J predict(const vector<Group> &held, int side, const Pose &transform, const Camera &target, Job &job) {
    J rows = J::array(), missing = J::array();
    vector<double> errors;
    for (auto &g : held) {
        job.check();
        auto &source = g.sides[side], &other = g.sides[1 - side];
        if (!source.pose || other.view.p.empty()) {
            missing.push_back(g.id);
            continue;
        }
        auto pose = compose(transform, *source.pose);
        J pixels = J::array();
        double rms = evaluate(other.view, pose, target, errors, &pixels);
        rows.push_back({{"group_id", g.id},
                        {"source_frame", source.view.id},
                        {"target_frame", other.view.id},
                        {"pixels", std::move(pixels)},
                        {"points", other.view.p.size()},
                        {"rms_px", rms},
                        {"source_pose", matrix(*source.pose)},
                        {"target_reversed", other.flipped},
                        {"source_reversed", source.flipped}});
    }
    require(!errors.empty(), "no independent predictions in one direction");
    return {{"prediction",
             {{"median_px", quantile(errors, .5)},
              {"p95_px", quantile(errors, .95)},
              {"points", errors.size()},
              {"groups", rows.size()}}},
            {"per_group", rows},
            {"missing_groups", missing},
            {"matrix", matrix(transform)},
            {"unit", "m"}};
}
} // namespace
J solvePair(const J &rig, bool review, double measured, Job &job) {
    job.check("检查双目清单与留出分区");
    auto &cfg = rig.at("manifest");
    auto ids = cfg.at("sensors").get<vector<string>>();
    require(ids.size() == 2 && ids[0] != ids[1], "exactly two distinct cameras required");
    require(std::isfinite(measured) && measured >= 0, "invalid measured baseline");
    auto &target = rig.at("target");
    if (review) {
        require(rig.at("association") == "dataset_pair" && target.at("kind") == "checkerboard" &&
                    measured == 0,
                "review requires dataset pairs and a checkerboard without baseline comparison");
    } else {
        auto rule = rig.at("association").get<string>();
        require(rule == "trigger" || rule == "stationary" || rule == "time",
                "dataset pairs cannot serve as synchronized fit groups");
        require(target.contains("measured_feature_mm"), "board measurement missing");
    }
    Camera k[2];
    for (int i = 0; i < 2; i++) {
        auto &p = rig.at("profiles").at(ids[i]);
        k[i] = camera(p.at("model"), p.at("parameters"));
    }
    J out = {{"schema_version", 2},
             {"task", "rig_pair"},
             {"mode", review ? "dataset_review" : "calibration"},
             {"status", review ? "nominal_scale_sync_unknown" : "requires_hardware_review"},
             {"profiles", rig.at("profiles")},
             {"reference", ids[0]},
             {"target", target},
             {"association", rig.at("association")},
             {"rig_digest", digest(rig.dump())},
             {"excluded", J::array()},
             {"unmatched", rig.value("unmatched", J::array())}};
    if (review)
        out["pair_source"] = cfg.at("pair_source");
    vector<Group> fit, held;
    std::set<size_t> used;
    for (auto &row : rig.at("groups")) {
        job.check();
        Group g;
        g.id = row.at("group_id");
        auto split = row.at("split").get<string>();
        if (!review && split != "fit" && split != "holdout")
            continue;
        auto &members = row.at("members");
        require(members.size() == 2, "incomplete group");
        string partition;
        for (int i = 0; i < 2; i++) {
            auto &m = members.at(i);
            auto index = m.at("index").get<size_t>();
            auto &sample = rig.at("observations").at(index);
            require(used.insert(index).second && m.at("sensor_id") == ids[i] &&
                        sample.at("sensor_id") == ids[i],
                    "reused frame or sensor mismatch");
            if (review) {
                auto part = cfg.at("frames").at(index).value("review_partition", "");
                require(split == "inspection" && (part == "development" || part == "evaluation") &&
                            (!i || partition == part),
                        "new inspection experiment with explicit review_partition required");
                partition = part;
            }
            g.sides[i] = readObservation(sample, target, review, k[i]);
        }
        auto &a = g.sides[0], &b = g.sides[1];
        if (review ? partition == "evaluation" : split == "holdout") {
            held.push_back(std::move(g));
            continue;
        }
        if ((!review && !row.at("eligible_for_fit").get<bool>()) || !a.pose || !b.pose) {
            out["excluded"].push_back({{"group_id", g.id}, {"reason", "unresolved_or_ineligible"}});
            continue;
        }
        g.board = *a.pose;
        g.relative = compose(*b.pose, inverse(g.board));
        g.weight = std::sqrt(double(a.view.p.size()) * b.view.p.size()) / (1 + a.rms * a.rms + b.rms * b.rms);
        fit.push_back(std::move(g));
    }
    require(!held.empty(), "holdout groups required");
    job.check("锁定内参，联合优化双目外参与每组板姿态");
    auto relative = optimize(fit, k, out, job);
    out["fit_groups"] = fit.size();
    out["baseline_mm"] = 1000 * norm(relative.t());
    out["measured_baseline_mm"] = measured > 0 ? J(measured) : J(nullptr);
    out["baseline_delta_mm"] = measured > 0 ? J(1000 * norm(relative.t()) - measured) : J(nullptr);
    for (auto &g : fit) {
        vector<double> errors;
        auto a = evaluate(g.sides[0].view, g.board, k[0], errors);
        auto b = evaluate(g.sides[1].view, compose(relative, g.board), k[1], errors);
        out["boards"].push_back({{"group_id", g.id},
                                 {"matrix", matrix(g.board)},
                                 {"unit", "m"},
                                 {"rms_px", {a, b}},
                                 {"reversed", {g.sides[0].flipped, g.sides[1].flipped}}});
    }
    job.check("双向跨机预测");
    for (int side = 0; side < 2; side++) {
        J d = predict(held, side, side ? inverse(relative) : relative, k[1 - side], job);
        d["from"] = ids[side];
        d["to"] = ids[1 - side];
        out["directions"].push_back(std::move(d));
    }
    return out;
}
void exportPair(const J &result, const fs::path &output, Job &job) {
    job.check();
    auto dest = fs::absolute(output).lexically_normal();
    require(!dest.filename().empty() && !fs::exists(dest), "choose a new result directory");
    auto tmp = dest;
    tmp += ".tmp-" + std::to_string(cv::getTickCount());
    if (!fs::create_directories(tmp))
        throw std::runtime_error("cannot stage pair result");
    try {
        writeFile(tmp / "pair.json", result.dump(2));
        auto check = J::parse(bytes(tmp / "pair.json"));
        auto &d = check.at("directions");
        auto closure = compose(decode(d.at(0).at("matrix")), decode(d.at(1).at("matrix")));
        require(check == result && norm(closure.t()) < 1e-8 && norm(closure.rot() - R::eye()) < 1e-8,
                "pair readback mismatch");
        publishDirectory(tmp, dest, job);
    } catch (...) {
        std::error_code ec;
        fs::remove_all(tmp, ec);
        throw;
    }
}
} // namespace studio
