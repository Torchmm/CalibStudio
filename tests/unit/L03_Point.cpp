#include "li/LiSolver.hpp"
#include "li/PointPlaneFactor.hpp"
using namespace studio;
using namespace studio::trajectory;
namespace {
TEST(L03, TimeAndLever) {
    Spline path({0, 50000000, 10});
    for (int j = 0; j < 10; j++)
        path.p[j] = Vec3((j - 1) * .05, 0, 0);
    auto support = path.grid.support(150000000, -25000000, 25000000);
    ASSERT_TRUE(support);
    li::PointPlaneFactor factor{*support, Vec3(1., 0, 0), Vec3(1.24, 0, 0), Vec3::UnitX(), 1.};
    auto params = path.blocks(*support);
    Quatd q = Quatd::Identity();
    Vec3 t(.08, 0, 0);
    double shift = .01, out = 0;
    params.insert(params.end(), {q.coeffs().data(), t.data(), &shift});
    ASSERT_TRUE(factor(params.data(), &out));
    EXPECT_NEAR(out, 0, 1e-12);
    shift = -.01;
    ASSERT_TRUE(factor(params.data(), &out));
    EXPECT_NEAR(out, -.02, 1.e-12);
    shift = .04;
    EXPECT_FALSE(factor(params.data(), &out));
}
struct Difference {
    template <class T> bool operator()(const T *x, const T *y, T *r) const {
        r[0] = x[0] - y[0];
        r[1] = x[1];
        return true;
    }
};
TEST(L03, EliminateUnobservableTrajectory) {
    ceres::Problem p;
    double x[2]{}, y = 0;
    p.AddResidualBlock(new ceres::AutoDiffCostFunction<Difference, 2, 2, 1>(new Difference), nullptr, x, &y);
    auto info = li::information(p, {x}, {1., 1.});
    EXPECT_EQ(info.at("rank"), 1);
    EXPECT_EQ(info.at("weak_modes").size(), 1);
}
} // namespace
