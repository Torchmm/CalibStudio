#include "LiSolver.hpp"
#include <Eigen/SparseCholesky>
#include <Eigen/Eigenvalues>
namespace studio::li {
J information(ceres::Problem &problem, const vector<double *> &interest, const vector<double> &scales) {
    using Sparse = Eigen::SparseMatrix<double>;
    using Matrix = Eigen::MatrixXd;
    ceres::Problem::EvaluateOptions options;
    options.parameter_blocks = interest;
    options.num_threads = 4;
    vector<double *> all;
    problem.GetParameterBlocks(&all);
    int n = 0;
    for (auto x : interest) {
        rig::require(!problem.IsParameterBlockConstant(x), "cannot marginalize a constant as observable");
        n += problem.ParameterBlockTangentSize(x);
    }
    rig::require(n > 0 && n == int(scales.size()), "missing tangent scales");
    for (auto x : all)
        if (!problem.IsParameterBlockConstant(x) &&
            std::find(interest.begin(), interest.end(), x) == interest.end())
            options.parameter_blocks.push_back(x);
    ceres::CRSMatrix crs;
    double cost = 0;
    rig::require(problem.Evaluate(options, &cost, nullptr, nullptr, &crs), "nonfinite linearization");
    Eigen::Map<const Eigen::SparseMatrix<double, Eigen::RowMajor>> j(
        crs.num_rows, crs.num_cols, crs.values.size(), crs.rows.data(), crs.cols.data(), crs.values.data());
    Sparse h = j.transpose() * j;
    Matrix reduced = h.topLeftCorner(n, n);
    int m = crs.num_cols - n;
    if (m > 0) {
        Sparse nuisance = h.bottomRightCorner(m, m);
        Matrix cross = h.bottomLeftCorner(m, n);
        // Damped rank-deficient nuisance solve, never a dense inverse of the trajectory normal matrix.
        for (int i = 0; i < m; i++)
            nuisance.coeffRef(i, i) += 1.e-10 * std::max(1., nuisance.coeff(i, i));
        Eigen::SimplicialLDLT<Sparse> solver;
        solver.compute(nuisance);
        rig::require(solver.info() == Eigen::Success, "nuisance elimination failed");
        Matrix y = solver.solve(cross);
        rig::require(y.allFinite(), "invalid reduced information");
        reduced.noalias() -= cross.transpose() * y;
    }
    Eigen::VectorXd s = Eigen::Map<const Eigen::VectorXd>(scales.data(), n);
    Matrix normalized = s.asDiagonal() * reduced * s.asDiagonal();
    Eigen::SelfAdjointEigenSolver<Matrix> eig(.5 * (normalized + normalized.transpose()));
    rig::require(eig.info() == Eigen::Success, "invalid information eigenproblem");
    double threshold = std::max(1e-6, eig.eigenvalues().maxCoeff() * 1.e-6);
    int rank = 0;
    J values = J::array(), weak = J::array();
    for (int i = 0; i < n; i++) {
        double v = eig.eigenvalues()[i];
        values.push_back(v);
        if (v > threshold)
            rank++;
        else {
            J mode = J::array();
            for (int k = 0; k < n; k++)
                mode.push_back(eig.eigenvectors()(k, i));
            weak.push_back(mode);
        }
    }
    return {{"rank", rank},
            {"dimension", n},
            {"scales", scales},
            {"threshold", threshold},
            {"eigenvalues", values},
            {"weak_modes", weak},
            {"conditioning", "fixed surfels and correspondences; relative nuisance damping 1e-10"},
            {"covariance", nullptr}};
}
} // namespace studio::li
