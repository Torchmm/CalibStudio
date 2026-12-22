#include "SparseSolve.hpp"
#include <Eigen/SparseCholesky>
#include <ceres/crs_matrix.h>
#include <ceres/manifold.h>
#include <chrono>
namespace studio::trajectory {
// Ceres provides the robustified local Jacobian even in builds without a sparse solver.
// Work in the tangent basis returned by Evaluate and retract using the same manifolds.
mono::J minimize(ceres::Problem &problem, int iterations, mono::Job &job) {
    using Sparse = Eigen::SparseMatrix<double>;
    using Vector = Eigen::VectorXd;
    auto now = []() { return std::chrono::steady_clock::now(); };
    auto start = now();
    ceres::Problem::EvaluateOptions options;
    options.num_threads = 4;
    std::vector<double *> all;
    problem.GetParameterBlocks(&all);
    for (auto x : all)
        if (!problem.IsParameterBlockConstant(x))
            options.parameter_blocks.push_back(x);
    if (options.parameter_blocks.empty())
        throw std::invalid_argument("no free parameters");
    struct Variable {
        double *x;
        int n, tangent;
        const ceres::Manifold *manifold;
        std::vector<double> previous;
    };
    std::vector<Variable> vars;
    for (auto x : options.parameter_blocks) {
        int n = problem.ParameterBlockSize(x);
        vars.push_back(
            {x, n, problem.ParameterBlockTangentSize(x), problem.GetManifold(x), std::vector<double>(n)});
    }
    double lambda = 1.e-5, initial = 0, cost = 0;
    mono::J steps = mono::J::array();
    std::string status = "iteration_limit";
    Eigen::SimplicialLDLT<Sparse> ldlt;
    for (int i = 0; i < iterations; i++) {
        job.check();
        ceres::CRSMatrix matrix;
        std::vector<double> values;
        if (!problem.Evaluate(options, &cost, &values, nullptr, &matrix) || !std::isfinite(cost))
            throw std::runtime_error("nonfinite VI Jacobian");
        if (i == 0)
            initial = cost;
        Eigen::Map<const Eigen::SparseMatrix<double, Eigen::RowMajor>> j(
            matrix.num_rows, matrix.num_cols, matrix.values.size(), matrix.rows.data(), matrix.cols.data(),
            matrix.values.data());
        Vector gradient = j.transpose() * Eigen::Map<Vector>(values.data(), values.size());
        if (gradient.lpNorm<Eigen::Infinity>() < 1.e-9) {
            status = "converged";
            break;
        }
        Sparse h = j.transpose() * j;
        Vector diag = h.diagonal().cwiseMax(1.e-8);
        for (auto &v : vars)
            std::copy_n(v.x, v.n, v.previous.data());
        bool accepted = false;
        for (int retry = 0; retry < 10; retry++) {
            job.check();
            Sparse damped = h;
            for (int k = 0; k < diag.size(); k++)
                damped.coeffRef(k, k) += lambda * diag[k];
            damped.makeCompressed();
            ldlt.compute(damped);
            if (ldlt.info() != Eigen::Success) {
                lambda *= 10;
                continue;
            }
            Vector direction = ldlt.solve(-gradient);
            if (!direction.allFinite())
                throw std::runtime_error("nonfinite tangent step");
            int ptr = 0;
            for (auto &v : vars) {
                auto increment = direction.data() + ptr;
                if (v.manifold) {
                    if (!v.manifold->Plus(v.previous.data(), increment, v.x))
                        throw std::runtime_error("invalid manifold step");
                } else
                    for (int k = 0; k < v.n; k++) {
                        v.x[k] =
                            std::clamp(v.previous[k] + increment[k], problem.GetParameterLowerBound(v.x, k),
                                       problem.GetParameterUpperBound(v.x, k));
                        increment[k] = v.x[k] - v.previous[k];
                    }
                ptr += v.tangent;
            }
            double proposal = 0;
            bool ok =
                problem.Evaluate(options, &proposal, nullptr, nullptr, nullptr) && std::isfinite(proposal);
            double expected = -direction.dot(gradient + .5 * (h * direction));
            double gain = ok && expected > 0 ? (cost - proposal) / expected : -1.;
            accepted = gain > 1.e-4;
            steps.push_back({{"cost", accepted ? proposal : cost},
                             {"step_norm", direction.norm()},
                             {"accepted", accepted},
                             {"lambda", lambda}});
            if (accepted) {
                if (cost - proposal < 1.e-7 * std::max(1.e-8, cost) || direction.norm() < 1.e-10)
                    status = "converged";
                cost = proposal;
                lambda = std::clamp(lambda * (gain > .75 ? .25 : gain < .25 ? 2. : 1.), 1.e-15, 1.e8);
                break;
            }
            for (auto &v : vars)
                std::copy(v.previous.begin(), v.previous.end(), v.x);
            lambda *= 5.;
        }
        if (!accepted) {
            status = "stalled";
            break;
        }
        if (status == "converged")
            break;
    }
    return {{"iterations", steps},
            {"initial_cost", initial},
            {"final_cost", cost},
            {"status", status},
            {"seconds", std::chrono::duration<double>(now() - start).count()},
            {"backend", "ceres_jacobian_eigen_ldlt"}};
}
} // namespace studio::trajectory
