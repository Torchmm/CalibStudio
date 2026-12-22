#include "LcSolver.hpp"
#include "core/CalibrationService.hpp"
#include <ceres/ceres.h>
#include <ceres/rotation.h>
namespace studio::lc {
using rig::require;
namespace {
template <class T> void transform(const T *x, V p, T *q) {
    T raw[3]{T(p[0]), T(p[1]), T(p[2])};
    ceres::AngleAxisRotatePoint(x, raw, q);
    for (int j = 0; j < 3; j++)
        q[j] += x[3 + j];
}
struct Distance {
    V p, n;
    double d;
    template <class T> bool operator()(const T *x, T *r) const {
        T q[3];
        transform(x, p, q);
        r[0] = (q[0] * n[0] + q[1] * n[1] + q[2] * n[2] + d) / .01;
        return true;
    }
};
struct Edge {
    V p;
    Camera k;
    P a, normal;
    double sigma;
    template <class T> bool operator()(const T *x, T *r) const {
        T q[3], c[9], u[2];
        transform(x, p, q);
        for (int j = 0; j < 9; j++)
            c[j] = T(k.a[j]);
        if (!proj(k.m, c, q, u))
            return false;
        r[0] = ((u[0] - a.x) * normal.x + (u[1] - a.y) * normal.y) / sigma;
        return true;
    }
};
// Freeze local tangents to the projected boundary. An observed extreme must be close
// to the correct side and the return set must support all four sides.
vector<Edge> edges(const Pair &g, const Pose &seed, V center, double w, double h, Camera k, double sigma) {
    if (sigma <= 0)
        return {};
    auto &l = g.row->at("lidar");
    auto &c = l.at("candidates").at(l.at("selected").get<size_t>());
    if (c.at("coverage") < .92 || g.row->at("inliers").size() < 250)
        return {};
    auto basis = rig::decode(g.row->at("camera").at("T_C_B")).rot();
    auto R = seed.rot();
    vector<Edge> result;
    for (int side = 0; side < 4; side++) {
        V normal = basis * V(side < 2 ? 1. : 0., side < 2 ? 0. : 1., 0) * (side % 2 ? 1. : -1.);
        V tangent = basis * V(side < 2 ? 0. : 1., side < 2 ? 1. : 0., 0);
        double width = (side < 2 ? w : h) * .5, length = (side < 2 ? h : w) * .5;
        std::array<std::optional<V>, 10> pick;
        std::array<double, 10> best{};
        for (auto &pt : g.row->at("inliers")) {
            V p = vec(pt), q = R * p + seed.t() - center;
            double t = tangent.dot(q) / length, d = normal.dot(q);
            if (std::abs(t) >= .98)
                continue;
            int j = std::clamp(int(5 * (1 + t)), 0, 9);
            if (d > best[j]) {
                best[j] = d;
                pick[j] = p;
            }
        }
        int count = 0;
        for (int j = 0; j < 10; j++) {
            if (!pick[j] || std::abs(best[j] - width) > .03)
                continue;
            V p = *pick[j],
              origin = center + normal * width + tangent * tangent.dot(R * p + seed.t() - center);
            P a, b, m;
            if (!k.project(origin, a) || !k.project(origin + .002 * tangent, b) ||
                !k.project(origin - .002 * tangent, m) || norm(b - m) < 1e-6)
                continue;
            result.push_back({p, k, a, P(m.y - b.y, b.x - m.x) / norm(b - m), sigma});
            ++count;
        }
        if (count < 6)
            return {};
    }
    return result;
}
struct Stop : ceres::IterationCallback {
    Job &job;
    explicit Stop(Job &j) : job(j) {}
    ceres::CallbackReturnType operator()(const ceres::IterationSummary &) override {
        return job.cancel ? ceres::SOLVER_ABORT : ceres::SOLVER_CONTINUE;
    }
};
} // namespace
J solve(const J &doc, Job &job) {
    require(doc.at("task") == "lc_extract", "expected lc_extract");
    auto &req = doc.at("request");
    auto surface = req.value("surface", J::object());
    double h = surface.value("signed_offset_mm", 0.) * .001;
    double thickness = surface.value("thickness_mm", 0.) * .001;
    double sigma = surface.value("edge_sigma_px", 0.);
    require(std::abs(h) <= thickness && thickness < 1 && sigma >= 0 && std::isfinite(sigma),
            "invalid signed offset, thickness or edge uncertainty");
    auto k = loadCamera(req.at("profile"));
    vector<Pair> obs;
    bool assisted = false;
    std::set<string> ids;
    int flipped = 0;
    for (auto &g : doc.at("groups")) {
        require(ids.insert(g.at("id").get<string>()).second, "duplicate static pose");
        if (g.at("split") != "fit" || !g.contains("inliers"))
            continue;
        obs.push_back(pair(g));
        flipped += int(obs.back().corrected);
        assisted |= g.at("lidar").at("assisted").get<bool>();
    }
    job.check("多姿态法向配准");
    auto seed = initialize(obs, h, job);
    auto pose = seed.pose;
    auto &diag = seed.surface;
    diag["thickness_mm"] = surface.contains("thickness_mm") ? surface.at("thickness_mm") : J(nullptr);
    diag["signed_offset_mm"] = 1000 * h;
    diag["source"] = surface.contains("signed_offset_mm") ? "configured" : "assumed_coincident";
    diag["normal_convention"] = "toward sensor; d_reflect = d_print - h";
    J keep = J::array(), reject = J::array();
    ceres::Problem problem;
    int edgeCount = 0, planeCount = 0;
    for (int i = 0; i < int(obs.size()); i++) {
        auto &g = obs[i];
        if (std::find(seed.accepted.begin(), seed.accepted.end(), i) == seed.accepted.end()) {
            reject.push_back(g.id);
            continue;
        }
        keep.push_back(g.id);
        job.check("构建点面因子 " + g.id);
        auto &points = g.row->at("inliers");
        require(points.size() >= 8, "insufficient inliers");
        size_t count = std::min<size_t>(points.size(), 1200);
        auto loss = new ceres::ScaledLoss(new ceres::HuberLoss(2.), g.weight / count, ceres::TAKE_OWNERSHIP);
        for (size_t j = 0; j < count; j++) {
            auto p = vec(points.at(j * points.size() / count));
            auto f = new ceres::AutoDiffCostFunction<Distance, 1, 6>(new Distance{p, g.nC, g.dC - h});
            problem.AddResidualBlock(f, loss, pose.a.data());
            ++planeCount;
        }
        auto sides =
            edges(g, seed.pose, g.cC + h * g.nC, doc.at("extent_m")[0], doc.at("extent_m")[1], k, sigma);
        if (!sides.empty()) {
            auto edgeLoss = new ceres::ScaledLoss(new ceres::HuberLoss(2.), .25 * g.weight / sides.size(),
                                                  ceres::TAKE_OWNERSHIP);
            for (auto &x : sides) {
                auto f = new ceres::AutoDiffCostFunction<Edge, 1, 6>(new Edge(x));
                problem.AddResidualBlock(f, edgeLoss, pose.a.data());
                ++edgeCount;
            }
        }
    }
    Stop stop(job);
    ceres::Solver::Options options;
    options.callbacks.push_back(&stop);
    options.linear_solver_type = ceres::DENSE_QR;
    options.max_num_iterations = 60;
    ceres::Solver::Summary summary;
    ceres::Solve(options, &problem, &summary);
    job.check();
    require(summary.IsSolutionUsable() && summary.termination_type == ceres::CONVERGENCE,
            "LC optimization failed");
    J iterations = J::array();
    for (auto &i : summary.iterations)
        iterations.push_back(
            {{"iteration", i.iteration}, {"cost", i.cost}, {"accepted", i.step_is_successful}});
    return {{"task", "lc_solve"},
            {"schema_version", 2},
            {"T_C_L", rig::matrix(pose)},
            {"T_L_C", rig::matrix(rig::inverse(pose))},
            {"seed", rig::matrix(seed.pose)},
            {"delta_s", nullptr},
            {"time_status", "not_estimated_static"},
            {"flipped_normals", flipped},
            {"surface", diag},
            {"assisted", assisted},
            {"condition", seed.condition},
            {"fit_ids", keep},
            {"rejected_ids", reject},
            {"pose_rejection_ratio", double(reject.size()) / obs.size()},
            {"plane_factors", planeCount},
            {"edge_factors", edgeCount},
            {"iterations", iterations},
            {"units", "m"},
            {"source_digest", digest(doc.dump())},
            {"verified", false}};
}
} // namespace studio::lc
