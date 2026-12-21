#include "Bundle.hpp"
#include <ceres/ceres.h>
#include <ceres/rotation.h>
namespace mono {
struct Residual {
    int m;
    V x;
    P p;
    template <class T> bool operator()(const T *k, const T *pose, T *e) const {
        T b[] = {T(x[0]), T(x[1]), T(0)}, v[3];
        ceres::AngleAxisRotatePoint(pose, b, v);
        for (int i = 0; i < 3; i++)
            v[i] += pose[i + 3];
        if (!proj(m, k, v, e))
            return false;
        e[0] -= p.x;
        e[1] -= p.y;
        return true;
    }
};
// The reduced Jacobian has unit-norm columns. Undo that scaling before
// interpreting covariance in pixels and native distortion parameter units.
static J uncertainty(const J &stage, const cv::Mat &vt, const vector<double> &spectrum,
                     const vector<double> &scales, int rank, int poses, double rss, int downweighted) {
    auto &order = stage.at("free");
    int n = int(order.size());
    int dof = 2 * stage.at("points").get<int>() - 6 * poses - n;
    J result = {{"available", false},
                {"method", "local_linear_fit_only"},
                {"assumption", "independent isotropic pixel errors; exact board geometry; fixed locks"},
                {"order", order},
                {"rank", rank},
                {"dof", dof},
                {"downweighted", downweighted},
                {"column_norms", scales},
                {"sigma_px", nullptr},
                {"stddev", nullptr},
                {"covariance", nullptr}};
    auto unavailable = [&](string reason) {
        result["reason"] = reason;
        return result;
    };
    if (!n)
        return unavailable("all_locked");
    if (rank != n)
        return unavailable("rank_deficient");
    if (dof <= 0)
        return unavailable("insufficient_dof");
    if (downweighted)
        return unavailable("huber_active");
    if (!std::isfinite(rss) || rss <= 0)
        return unavailable("unresolved_noise");
    for (string name : order)
        if (stage.at("bounds").contains(name))
            for (double bound : stage.at("bounds").at(name))
                if (std::abs(stage.at("parameters").at(name).get<double>() - bound) < 1e-5)
                    return unavailable("bound_active");
    double sigma = sqrt(rss / dof);
    cv::Mat factor(n, n, CV_64F);
    for (int i = 0; i < n; i++)
        for (int j = 0; j < n; j++)
            factor.at<double>(i, j) = sigma * vt.at<double>(j, i) / (scales[i] * spectrum[j]);
    cv::Mat cov = factor * factor.t();
    if (!cv::checkRange(cov, true))
        return unavailable("nonfinite_covariance");
    J matrix = J::array(), deviations = J::object();
    for (int i = 0; i < n; i++) {
        if (!(cov.at<double>(i, i) > 0))
            return unavailable("unresolved_variance");
        deviations[order.at(i).get<string>()] = sqrt(cov.at<double>(i, i));
        matrix.push_back(vector<double>(cov.ptr<double>(i), cov.ptr<double>(i) + n));
    }
    result["sigma_px"] = sigma;
    result["stddev"] = deviations;
    result["covariance"] = matrix;
    result["available"] = true;
    return result;
}
// Eliminate each board's six rigid pose columns before the intrinsic SVD.
static J rankReport(const Seed &s, const Views &vs, const J &stage, double huber, J &estimate) {
    auto &free = stage.at("free");
    double rss = 0;
    int downweighted = 0;
    vector<int> indices;
    for (int i = 0; i < s.k.count(); ++i)
        if (std::find(free.begin(), free.end(), names[s.k.m][i]) != free.end())
            indices.push_back(i);
    int n = int(indices.size());
    cv::Mat reduced;
    J poses = J::object();
    for (size_t i = 0; i < vs.size(); i++) {
        auto &v = vs[i];
        cv::Mat pose(2 * int(v.p.size()), 6, CV_64F), intr(pose.rows, n, CV_64F);
        const double *blocks[] = {s.k.a.data(), s.poses[i].a.data()};
        for (size_t j = 0; j < v.p.size(); j++) {
            double camera[18], rigid[12], e[2];
            double *jac[] = {camera, rigid};
            ceres::AutoDiffCostFunction<Residual, 2, 9, 6> cost(new Residual{s.k.m, v.x[j], v.p[j]});
            if (!cost.Evaluate(blocks, e, jac))
                throw std::runtime_error("invalid derivative " + v.id);
            rss += e[0] * e[0] + e[1] * e[1];
            downweighted += std::hypot(e[0], e[1]) > huber;
            for (int k = 0; k < 2; k++) {
                int row = 2 * int(j) + k;
                for (int c = 0; c < 6; c++)
                    pose.at<double>(row, c) = rigid[6 * k + c];
                for (int c = 0; c < n; c++)
                    intr.at<double>(row, c) = camera[9 * k + indices[c]];
            }
        }
        cv::Mat singular;
        cv::SVD::compute(pose, singular);
        int rank = cv::countNonZero(singular > singular.at<double>(0) * 1e-10);
        if (rank < 6)
            throw std::runtime_error("pose rank deficient " + v.id);
        poses[v.id] = rank;
        if (n) {
            cv::Mat coeff;
            cv::solve(pose, intr, coeff, cv::DECOMP_SVD);
            cv::Mat residual = intr - pose * coeff;
            reduced.push_back(residual);
        }
    }
    vector<double> scales;
    for (int c = 0; c < n; c++) {
        cv::Mat col = reduced.col(c);
        double scale = cv::norm(col);
        scales.push_back(scale);
        if (scale > 1e-12)
            col /= scale;
        else
            col.setTo(0);
    }
    vector<double> spectrum;
    cv::Mat u, vt;
    int rank = 0;
    if (n) {
        cv::SVD::compute(reduced, spectrum, u, vt);
        for (auto d : spectrum)
            if (d > spectrum.front() * 1e-8)
                rank++;
    }
    estimate = uncertainty(stage, vt, spectrum, scales, rank, int(vs.size()), rss, downweighted);
    return {{"pose_rank", poses},
            {"free", n},
            {"intrinsic_rank", rank},
            {"normalized_singular_values", spectrum},
            {"relative_cutoff", 1e-8}};
}
struct Stop : ceres::IterationCallback {
    Job *job = nullptr;
    ceres::CallbackReturnType operator()(const ceres::IterationSummary &) override {
        return job->cancel ? ceres::SOLVER_ABORT : ceres::SOLVER_CONTINUE;
    }
};
bool refine(Seed &s, const Views &vs, int stage, const Request &r, Job &job, J &log) {
    job.check();
    auto &k = s.k;
    double *a = k.a.data();
    ceres::Problem prob;
    double h = r.options.value("loss_scale_px", 1.5);
    if (h <= 0)
        throw std::invalid_argument("loss_scale_px");
    int n = 0;
    auto order = std::make_shared<ceres::ParameterBlockOrdering>();
    for (size_t i = 0; i < vs.size(); i++) {
        auto &v = vs[i];
        auto p = s.poses.at(i).a.data();
        order->AddElementToGroup(p, 0);
        for (size_t j = 0; j < v.p.size(); j++) {
            n++;
            prob.AddResidualBlock(
                new ceres::AutoDiffCostFunction<Residual, 2, 9, 6>(new Residual{k.m, v.x[j], v.p[j]}),
                new ceres::HuberLoss(h), a, p);
        }
    }
    order->AddElementToGroup(a, 1);
    vector<int> fixed;
    vector<string> free;
    auto locks = r.options.value("locks", vector<string>{});
    for (int i = 0; i < 9; i++) {
        if (i >= k.count() || !stage || (stage == 1 && i >= 4) ||
            (i == 8 && !r.options.value("estimate_k3_radtan", true)) ||
            std::find(locks.begin(), locks.end(), names[k.m][i]) != locks.end())
            fixed.push_back(i);
        else
            free.push_back(names[k.m][i]);
    }
    if (free.empty())
        prob.SetParameterBlockConstant(a);
    else if (!fixed.empty())
        prob.SetManifold(a, new ceres::SubsetManifold(9, fixed));
    J bounds = J::object();
    auto bound = [&](int i, double lo, double hi) {
        bounds[names[k.m][i]] = {lo, hi};
        if (a[i] < lo || a[i] > hi)
            throw std::invalid_argument("initial outside " + names[k.m][i]);
        prob.SetParameterLowerBound(a, i, lo);
        prob.SetParameterUpperBound(a, i, hi);
    };
    bound(0, 1, 20. * r.w);
    bound(1, 1, 20. * r.w);
    if (k.m == 2) {
        bound(4, -.95, .95);
        bound(5, .001, .999);
    }
    if (k.m == 3) {
        bound(4, .001, .999);
        bound(5, .05, 5);
    }
    ceres::Solver::Options opt;
    Stop stop;
    stop.job = &job;
    opt.callbacks.push_back(&stop);
    opt.linear_solver_type = ceres::DENSE_SCHUR;
    opt.linear_solver_ordering = order;
    opt.max_num_iterations = stage == 2 ? r.options.value("max_iterations", 100) : 20;
    opt.function_tolerance = 1e-10;
    opt.minimizer_progress_to_stdout = false;
    opt.logging_type = ceres::SILENT;
    ceres::Solver::Summary t;
    ceres::Solve(opt, &prob, &t);
    job.check();
    J it = J::array();
    for (auto &i : t.iterations)
        it.push_back({i.iteration, i.cost, i.cumulative_time_in_seconds});
    log.push_back({{"stage", stage},
                   {"free", free},
                   {"bounds", bounds},
                   {"points", n},
                   {"cost", t.final_cost},
                   {"initial_cost", t.initial_cost},
                   {"iterations_cost_seconds", it},
                   {"time_s", t.total_time_in_seconds},
                   {"stop", t.message},
                   {"parameters", k.params()}});
    return t.IsSolutionUsable() && (stage != 2 || t.termination_type == ceres::CONVERGENCE);
}
Seed solve(const Request &r, int m, Job &job, J &log) {
    job.check("初始化 " + models.at(m));
    auto vs = training(r);
    log = J::object();
    std::set<std::pair<int, int>> centers;
    for (auto &v : vs) {
        P p{};
        for (auto x : v.p)
            p += x;
        p *= 1. / v.p.size();
        centers.emplace(int(p.x * 10), int(p.y * 10));
    }
    if (centers.size() < 2)
        throw std::invalid_argument("repeated pose");
    auto trials = initialize(vs, m, r, job, log["candidates"]);
    double best = INFINITY;
    Seed out;
    for (auto s : trials) {
        job.check("联合优化 " + models[m]);
        J stages;
        auto start = s.k.params();
        bool ok = true;
        try {
            for (int i = 0; i <= 2 && ok; i++)
                ok = refine(s, vs, i, r, job, stages);
            double cost = score(s, vs, r.options.value("loss_scale_px", 1.5));
            double tilt = 0;
            for (size_t i = 0; i < vs.size(); i++) {
                auto rot = s.poses[i].rot();
                tilt = std::max(tilt, acos(std::min(1., abs(rot(2, 2)))));
                for (auto x : vs[i].x) {
                    V d = rot * x + s.poses[i].t(), u;
                    P p;
                    if (!s.k.project(d, p) || !s.k.ray(p, u) || norm(cv::normalize(d) - u) > 1e-5)
                        ok = false;
                }
            }
            if (tilt < .035) {
                ok = false;
                log["degenerate"] = "fronto-parallel";
            }
            log["attempts"].push_back({{"start", start},
                                       {"end", s.k.params()},
                                       {"valid", ok},
                                       {"cost_rms", cost},
                                       {"last", stages.back()["stop"]}});
            if (ok && cost < best) {
                out = s;
                best = cost;
                log["initial"] = start;
                log["source"] = s.source;
                log["stages"] = stages;
            }
        } catch (const std::exception &e) {
            log["attempts"].push_back({{"error", e.what()}});
        }
    }
    if (!std::isfinite(best))
        throw std::runtime_error("no converged invertible solution: inspect attempts and tilt");
    log["rank"] = rankReport(out, vs, log.at("stages").back(), r.options.value("loss_scale_px", 1.5),
                             log["uncertainty"]);
    if (log["rank"]["intrinsic_rank"] != log["rank"]["free"])
        throw std::runtime_error("rank deficient intrinsics: add tilted views at different distances");
    log["rms_px"] = score(out, vs);
    return out;
}
} // namespace mono
