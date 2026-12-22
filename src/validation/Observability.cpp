#include "Observability.hpp"
#include <Eigen/SparseCholesky>
#include <Eigen/SparseQR>
#include <Eigen/Eigenvalues>
namespace studio::validation {
using rig::require;
namespace {
using Matrix = Eigen::MatrixXd;
using Sparse = Eigen::SparseMatrix<double>;
using Vector = Eigen::VectorXd;
vector<double> list(const Vector &v) {
    return {v.data(), v.data() + v.size()};
}
J spectrum(const Matrix &input, const vector<double> &scales) {
    int n = int(scales.size());
    Matrix h = .5 * (input + input.transpose());
    require(h.allFinite() && n > 0, "invalid reduced information");
    Eigen::SelfAdjointEigenSolver<Matrix> e(h);
    require(e.info() == Eigen::Success, "information decomposition failed");
    auto &val = e.eigenvalues();
    auto &dir = e.eigenvectors();
    double tol = std::max(1.e-6, 1.e-6 * val.maxCoeff());
    J rows = J::array(), weak = J::array(), correlations = J::array();
    for (int i = 0; i < n; i++) {
        rows.push_back(list(h.row(i).transpose()));
        if (val[i] <= tol)
            weak.push_back(list(dir.col(i)));
    }
    // A conditional correlation is meaningful only in the identifiable subspace.
    if (weak.empty()) {
        Matrix cov = dir * val.cwiseInverse().asDiagonal() * dir.transpose();
        for (int i = 0; i < n; i++)
            for (int j = 0; j < i; j++) {
                double r = cov(i, j) / sqrt(cov(i, i) * cov(j, j));
                if (std::abs(r) >= .98)
                    correlations.push_back({j, i, r});
            }
    }
    return {{"dimension", n},
            {"rank", n - int(weak.size())},
            {"threshold", tol},
            {"eigenvalues", list(val)},
            {"weak_modes", weak},
            {"weakest", list(dir.col(0))},
            {"scales", scales},
            {"scaled_matrix", rows},
            {"correlation_threshold", .98},
            {"high_correlations", weak.empty() ? correlations : J(nullptr)},
            {"covariance", nullptr}};
}
Matrix restore(const J &d) {
    int n = d.at("dimension");
    Matrix h(n, n);
    for (int i = 0; i < n; i++)
        for (int j = 0; j < n; j++)
            h(i, j) = d.at("scaled_matrix").at(i).at(j);
    return h;
}
} // namespace
J marginal(ceres::Problem &problem, const vector<double *> &x, const vector<double> &scales,
           const vector<ceres::ResidualBlockId> &rows) {
    ceres::Problem::EvaluateOptions opt;
    opt.parameter_blocks = x;
    opt.residual_blocks = rows;
    opt.num_threads = 4;
    vector<double *> all;
    problem.GetParameterBlocks(&all);
    int n = 0;
    for (auto p : x) {
        require(!problem.IsParameterBlockConstant(p), "locked target in observability");
        n += problem.ParameterBlockTangentSize(p);
    }
    require(n > 0 && n == int(scales.size()), "invalid marginal scales");
    for (auto p : all)
        if (!problem.IsParameterBlockConstant(p) && std::find(x.begin(), x.end(), p) == x.end())
            opt.parameter_blocks.push_back(p);
    ceres::CRSMatrix crs;
    double cost;
    require(problem.Evaluate(opt, &cost, nullptr, nullptr, &crs), "invalid linearization");
    Eigen::Map<const Eigen::SparseMatrix<double, Eigen::RowMajor>> j(
        crs.num_rows, crs.num_cols, crs.values.size(), crs.rows.data(), crs.cols.data(), crs.values.data());
    Sparse h = j.transpose() * j;
    Matrix reduced = h.topLeftCorner(n, n);
    int m = crs.num_cols - n, rank = 0;
    string method = "none";
    constexpr double tol = 1.e-11;
    if (m) {
        Sparse a = h.bottomRightCorner(m, m);
        Matrix b = h.bottomLeftCorner(m, n);
        Vector scale = a.diagonal();
        for (int i = 0; i < m; i++)
            scale[i] = scale[i] > 0 ? 1. / sqrt(scale[i]) : 1.;
        a = Sparse(scale.asDiagonal() * a * scale.asDiagonal());
        b = scale.asDiagonal() * b;
        a.makeCompressed();
        Matrix y;
        Eigen::SimplicialLDLT<Sparse> ldlt;
        ldlt.compute(a);
        if (ldlt.info() == Eigen::Success && ldlt.vectorD().minCoeff() > tol) {
            y = ldlt.solve(b);
            rank = m;
            method = "scaled_ldlt";
        } else {
            // For PSD normal equations B lies in range(A). Any consistent solution
            // gives the same B^T Y as the minimum-norm solution, even with gauge modes.
            Eigen::SparseQR<Sparse, Eigen::COLAMDOrdering<int>> qr;
            qr.setPivotThreshold(tol);
            qr.compute(a);
            require(qr.info() == Eigen::Success, "rank revealing nuisance factorization failed");
            rank = int(qr.rank());
            y = qr.solve(b);
            method = "scaled_rank_qr";
        }
        require(y.allFinite(), "nonfinite nuisance solution");
        reduced.noalias() -= b.transpose() * y;
    }
    Vector s = Eigen::Map<const Vector>(scales.data(), n);
    J out = spectrum(s.asDiagonal() * reduced * s.asDiagonal(), scales);
    out["nuisance_rank"] = rank;
    out["nuisance_dimension"] = m;
    out["pivot_threshold"] = tol;
    out["elimination"] = method;
    out["residuals"] = crs.num_rows;
    out["conditioning"] =
        "fixed correspondences, free trajectory, gravity, bias, shared planes and landmarks marginalized";
    return out;
}
J diagnose(const J &data, const J &model, const vector<string> &labels, const J &priors) {
    require(priors.is_object() && labels.size() == data.at("dimension").get<size_t>(),
            "invalid prior specification");
    Matrix a = restore(data), b = restore(model);
    auto scales = data.at("scales").get<vector<double>>();
    for (auto &[name, value] : priors.items()) {
        auto k = std::find(labels.begin(), labels.end(), name);
        require(k != labels.end() && value.is_number() && value.get<double>() > 0,
                "unknown, locked or invalid prior");
        int i = int(k - labels.begin());
        b(i, i) += std::pow(scales[i] / value.get<double>(), 2);
    }
    J after = priors.empty() ? model : spectrum(b, scales);
    // Generalized eigenvalues measure how much information would disappear
    // if bias regularization and optional independent priors were withdrawn.
    Eigen::SelfAdjointEigenSolver<Matrix> e(b);
    require(e.info() == Eigen::Success, "invalid posterior information");
    Vector w = e.eigenvalues();
    for (int i = 0; i < w.size(); i++)
        w[i] = w[i] > after.at("threshold").get<double>() ? 1 / sqrt(w[i]) : 0.;
    Matrix root = e.eigenvectors() * w.asDiagonal();
    Matrix fraction = root.transpose() * (b - a) * root;
    Eigen::SelfAdjointEigenSolver<Matrix> diff(.5 * (fraction + fraction.transpose()));
    require(diff.info() == Eigen::Success, "prior comparison failed");
    double share = std::clamp(diff.eigenvalues().maxCoeff(), 0., 1.);
    Vector dominant = root * diff.eigenvectors().col(w.size() - 1);
    return {{"parameters", labels},
            {"data", data},
            {"with_priors", after},
            {"prior_sigma", priors},
            {"prior_fraction", share},
            {"prior_threshold", .9},
            {"prior_direction", list(dominant.normalized())},
            {"prior_dependent", share >= .9 || after.at("rank") > data.at("rank")}};
}
J excitation(const vector<V> &omega, const vector<V> &velocity, const vector<V> &normals) {
    J warnings = J::object();
    auto axes = [](const vector<V> &samples) {
        R h = R::zeros();
        for (auto v : samples)
            h += v * v.t();
        cv::Mat values, dirs;
        cv::eigen(cv::Mat(h * (1. / std::max<size_t>(1, samples.size()))), values, dirs);
        V d(values.at<double>(0), values.at<double>(1), values.at<double>(2));
        return std::make_pair(d, V(dirs.at<double>(2, 0), dirs.at<double>(2, 1), dirs.at<double>(2, 2)));
    };
    auto stats = [](const vector<V> &s) {
        V avg{};
        double ss = 0;
        for (auto v : s) {
            avg += v;
            ss += v.dot(v);
        }
        double count = double(std::max<size_t>(1, s.size()));
        return std::make_pair(norm(avg) / count,
                              sqrt(std::max(0., ss / count - avg.dot(avg) / (count * count))));
    };
    auto [g, u] = axes(omega);
    auto [n, weak] = axes(normals);
    auto [rate, scatter] = stats(omega);
    auto [speed, variation] = stats(velocity);
    if (omega.size() < 10)
        warnings["short_motion"] = "延长整机连续采集";
    else if (g[0] < .0025)
        warnings["low_rotation"] = "增加绕不同轴的正反转，改善杆臂约束";
    else {
        if (g[1] < .03 * g[0])
            warnings["single_axis"] = "增加垂直于当前转轴的旋转以约束轴向杆臂";
        if (scatter < .05 * rate)
            warnings["constant_rate"] = "改变转速并反向，分离时差与旋转";
    }
    if (velocity.size() >= 10 && speed > .08 && variation < .08 * speed && g[0] < .0025)
        warnings["straight_uniform"] = "增加启停和侧向加减速，分离时差与平移";
    if (normals.size() < 20 || n[0] < 1.e-9)
        warnings["few_planes"] = "增加静态平面观测";
    else if (n[1] < .03 * n[0])
        warnings["single_plane"] = "补采至少三个法向独立的平面";
    else if (n[2] < .03 * n[0])
        warnings["corridor"] = "离开长廊，补拍端墙并横向移动";
    return {{"warnings", warnings},
            {"rotation_samples", omega.size()},
            {"velocity_samples", velocity.size()},
            {"normal_samples", normals.size()},
            {"gyro_moment", {g[0], g[1], g[2]}},
            {"normal_moment", {n[0], n[1], n[2]}},
            {"weak_translation_axis", {weak[0], weak[1], weak[2]}},
            {"angular_scatter_rad_s", scatter},
            {"velocity_scatter_m_s", variation},
            {"axis_ratio_threshold", .03},
            {"min_angular_rms_rad_s", .05}};
}
} // namespace studio::validation
