#include "trajectory/ImuFactors.hpp"
using namespace studio::trajectory;
using namespace Eigen;
namespace {
TEST(D06, ExactSupportAndGaps) {
    studio::Ns a = 1520527958474741167;
    Grid g{a, 20000000, 15};
    auto w = g.support(a + 60000000, -1000000, 21000000);
    ASSERT_TRUE(w);
    EXPECT_EQ(w->first, 2);
    EXPECT_EQ(w->count, 6);
    EXPECT_EQ(w->local(0.), 1);
    EXPECT_EQ(w->local(-1.e-9), 0);
    EXPECT_FALSE(g.support(a, -1, 0));
    EXPECT_FALSE(g.support(a + 240000000, 0, 0));
    auto s = segments({a, a + 5000000, a + 10000000, a + 50000000, a + 55000000}, 8000000);
    ASSERT_EQ(s.size(), 2);
    EXPECT_FALSE(s.front().contains(a + 10000000, a + 50000000));
    EXPECT_THROW(segments({a, a}, 8000000), std::invalid_argument);
}
TEST(D06, PolynomialAndSpecificForce) {
    std::array<Vector3d, 4> p;
    std::array<Quaterniond, 4> q;
    for (int i = 0; i < 4; i++) {
        const double t = .02 * (i - 1);
        p[i] = {4., .4 * t, 1.5 * t * t};
        q[i] = Quaterniond::Identity();
    }
    auto s = evaluate(p, q, .35, .02);
    EXPECT_NEAR((s.v - Vector3d(0, .4, 3 * .007)).norm(), 0., 1e-11);
    EXPECT_NEAR((s.a - Vector3d(0, 0, 3)).norm(), 0., 1e-10);
    EXPECT_NEAR(s.omega.norm(), 0., 1.e-12);
    EXPECT_NEAR(s.specific({0, 0, -9.80665}).z(), 12.80665, 1e-10);
    for (auto &v : p)
        v.setZero();
    EXPECT_NEAR(evaluate(p, q, 0., .02).specific({0, 0, -9.80665}).z(), 9.80665, 1e-12);
}
TEST(D06, NoncommutingAngularVelocityAcceleration) {
    std::array<Vector3d, 4> x;
    std::array<Quaterniond, 4> q;
    for (int i = 0; i < 4; i++) {
        x[i].setZero();
        q[i] = Quaterniond(AngleAxisd(.015 * i * i, Vector3d(i + 1, 1, i * i - .5).normalized()));
    }
    q[2].coeffs() *= -1.;
    double u = .72, h = .02, du = 1.e-5;
    auto s = evaluate(x, q, u, h), l = evaluate(x, q, u - du, h), r = evaluate(x, q, u + du, h);
    AngleAxisd aa(l.q.conjugate() * r.q);
    EXPECT_LT((s.omega - aa.angle() * aa.axis() / (2 * h * du)).norm(), 1.e-7);
    EXPECT_LT((s.alpha - (r.omega - l.omega) / (2 * h * du)).norm(), 1.e-7);
}
} // namespace
namespace {
TEST(D06, UnionDerivativesAndRotationTangent) {
    Spline s({0, 20000000, 12});
    for (int i = 0; i < 12; i++) {
        s.p[i] = {.05 * i * i, .002 * i * i * i, -.11 * i};
        s.q[i] = expSO3<double>({.01 * i, -.001 * i * i, .003 * i * i});
    }
    auto w = s.grid.support(80000000, -22000000, 22000000).value();
    auto blocks = s.blocks(w);
    using T = ceres::Jet<double, 2>;
    std::vector<std::array<T, 4>> raw(blocks.size());
    std::vector<const T *> jets;
    for (int i = 0; i < int(blocks.size()); ++i) {
        for (int j = 0; j < (i < w.count ? 4 : 3); ++j)
            raw[i][j] = T(blocks[i][j]);
        jets.push_back(raw[i].data());
    }
    int control = 4 - w.first;
    auto pert = [&](double dx) { return s.q[4] * expSO3<double>({0., dx, 0.}); };
    Quat<T> r = s.q[4].cast<T>() * expSO3<T>({T(0), T(0., 1), T(0)});
    Eigen::Map<Quat<T>> rotated(raw[control].data());
    rotated = r;
    for (double dt : {-.021, -.001, 0., .009, .021}) {
        State<T> ad;
        ASSERT_TRUE(sample(w, jets.data(), T(dt, 0), ad));
        auto f = [&](double t, double dx) {
            auto q = pert(dx);
            blocks[control] = q.coeffs().data();
            State<double> out;
            EXPECT_TRUE(sample(w, blocks.data(), t, out));
            return out;
        };
        double h = 1.e-7;
        auto a = f(dt + h, 0.), b = f(dt - h, 0.), c = f(dt, h), d = f(dt, -h);
        for (int k = 0; k < 3; k++) {
            EXPECT_NEAR(ad.p[k].v[0], (a.p[k] - b.p[k]) / (2 * h), 1.e-7);
            EXPECT_NEAR(ad.omega[k].v[0], (a.omega[k] - b.omega[k]) / (2 * h), 1.e-5);
            EXPECT_NEAR(ad.omega[k].v[1], (c.omega[k] - d.omega[k]) / (2 * h), 1.e-6);
            EXPECT_NEAR(ad.alpha[k].a, ad.omega[k].v[0], 1.e-8);
        }
    }
}
TEST(D06, WhitenBiasAndFit) {
    Spline s({0, 20000000, 10});
    Bias bg(0, 130000000, 100000000), ba(0, 130000000, 100000000);
    Vec3 g(0, 0, -9.80665);
    Noise n{Vec3::Constant(.002), Vec3::Constant(.001)};
    ASSERT_NEAR(n.sigma(.01).x(), .02, 1.e-12);
    ASSERT_NEAR(n.sigma(.01, true).x(), .0001, 1.e-12);
    ceres::Problem problem;
    registerSpline(problem, s);
    registerGravity(problem, g);
    for (auto &q : s.q)
        problem.SetParameterBlockConstant(q.coeffs().data());
    for (auto &p : s.p)
        problem.SetParameterBlockConstant(p.data());
    problem.SetParameterBlockConstant(g.data());
    bg.connect(problem, n);
    ba.connect(problem, n);
    Vec3 wg(.01, -.02, .03), ac(.1, .05, -.04);
    for (int i = 0; i <= 13; i++) {
        studio::Ns t = 10000000LL * i;
        ImuFactor{{}, wg, n.sigma(.01), 0, false}.add(problem, s, bg, t, nullptr, {2.});
        ImuFactor{{}, ac - g, n.sigma(.01), 0, true}.add(problem, s, ba, t, &g, {2.});
    }
    ceres::Solver::Options opt;
    opt.linear_solver_type = ceres::DENSE_QR;
    opt.parameter_tolerance = 1.e-12;
    opt.gradient_tolerance = 1.e-12;
    ceres::Solver::Summary report;
    ceres::Solve(opt, &problem, &report);
    ASSERT_EQ(termination(report, 28, 28, false), "converged") << report.BriefReport();
    EXPECT_EQ(termination(report, 28, 0, false), "no_samples");
    EXPECT_EQ(termination(report, 28, 10, false), "lost_associations");
    EXPECT_EQ(termination(report, 28, 28, true), "at_bound");
    for (auto &x : bg.nodes)
        EXPECT_LT((x - wg).norm(), 1.e-7);
    for (auto &x : ba.nodes)
        EXPECT_LT((x - ac).norm(), 1.e-7);
    Score score;
    score.record({.3, 0, 0}, Vec3::Constant(.1), {2., 5.});
    score.record({.7, 0, 0}, Vec3::Constant(.1), {2., 5.});
    EXPECT_NEAR(score.cost, 4., 1.e-12);
    EXPECT_NEAR(score.white2, 9., 1.e-12);
    EXPECT_NEAR(score.physical2, .09, 1.e-12);
    EXPECT_EQ(score.rejected, 1);
}
} // namespace
