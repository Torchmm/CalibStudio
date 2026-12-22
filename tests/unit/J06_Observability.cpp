#include <gtest/gtest.h>
#include "validation/Observability.hpp"
namespace studio::validation {
struct Sum {
    template <class T> bool operator()(const T *x, const T *a, const T *b, T *r) const {
        r[0] = x[0] + a[0] + b[0];
        r[1] = x[1] * T(2);
        return true;
    }
};
TEST(J06_Observability, RankDeficientNuisanceAndPrior) {
    double x[2] = {0, 0}, a = 0, b = 0;
    ceres::Problem problem;
    problem.AddResidualBlock(new ceres::AutoDiffCostFunction<Sum, 2, 2, 1, 1>(new Sum), nullptr, x, &a, &b);
    auto d = marginal(problem, {x}, {1., .5}, {});
    EXPECT_EQ(d.at("nuisance_rank"), 1);
    EXPECT_EQ(d.at("rank"), 1);
    EXPECT_EQ(d.at("covariance"), nullptr);
    EXPECT_NEAR(d.at("eigenvalues")[1].get<double>(), 1., 1.e-8);
    auto comparison = diagnose(d, d, {"a", "b"}, {{"a", .01}});
    EXPECT_EQ(comparison.at("with_priors").at("rank"), 2);
    EXPECT_EQ(comparison.at("data").at("rank"), 1);
    EXPECT_TRUE(comparison.at("prior_dependent").get<bool>());
    EXPECT_THROW(diagnose(d, d, {"a", "b"}, {{"c", 1.}}), std::invalid_argument);
}
TEST(J06_Observability, MotionAndNormals) {
    vector<V> w(80, {0., 0., .4}), v(80, {1., 0., 0.}), n(80, {0., 0., 1.});
    auto a = excitation(w, v, n);
    EXPECT_TRUE(a["warnings"].contains("single_axis"));
    EXPECT_TRUE(a["warnings"].contains("constant_rate"));
    EXPECT_TRUE(a["warnings"].contains("single_plane"));
    for (int i = 0; i < 80; i++) {
        w[i] = V();
        if (i % 2)
            n[i] = V(0, 1, 0);
    }
    auto b = excitation(w, v, n);
    EXPECT_TRUE(b["warnings"].contains("straight_uniform"));
    EXPECT_TRUE(b["warnings"].contains("corridor"));
    EXPECT_FALSE(b["warnings"].contains("single_plane"));
    EXPECT_NEAR(std::abs(b["weak_translation_axis"][0].get<double>()), 1., 1.e-9);
}
} // namespace studio::validation
