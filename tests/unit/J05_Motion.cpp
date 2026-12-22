#include <gtest/gtest.h>
#include "lvi/MotionProjection.hpp"
namespace studio::lvi {
TEST(J05_Motion, DistinctExposureAndFiringTimes) {
    using namespace trajectory;
    for (double speed : {0., .1, 1.5, -1.5}) {
        Spline path({0, 50000000, 12});
        for (int i = 0; i < 12; i++) {
            double dt = (i - 1) * .05;
            path.q[i] = expSO3(Vec3(0, 0, dt * speed));
            path.p[i] = Vec3(2 * dt, 0, 0);
        }
        Pose il({0., 0., 0.}, {.1, 0., 0.}), ic({0., 0., 0.}, {.05, 0., 0.});
        auto result = projectMotion(path, il, ic, {1., .3, 2.}, 100000000, 192000000, 10000000, 8000000);
        auto expected = Pose({0., 0., -.20 * speed}, {}).rot() *
                            (Pose({0., 0., .11 * speed}, {}).rot() * V(1.1, .3, 2.) + V(-.18, 0, 0)) -
                        V(.05, 0., 0.);
        EXPECT_LT(norm(result - expected), 1.e-9);
        EXPECT_THROW(projectMotion(path, il, ic, {1., .3, 2.}, -50000000, 0, 0, 0), std::invalid_argument);
    }
}
} // namespace studio::lvi
