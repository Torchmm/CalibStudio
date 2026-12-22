#include <gtest/gtest.h>
#include "lvi/FeatureTracks.hpp"
using namespace studio;
TEST(J03_Rays, PositiveDepthRotationAndLongRange) {
    using namespace lvi;
    auto rays = [](V p, double step) {
        vector<Ray> list;
        for (int i = 0; i < 8; i++) {
            V o(i * step, 0., 0.);
            list.push_back({o, (p - o) / norm(p - o)});
        }
        return list;
    };
    V x, target(.05, -.24, 3.8);
    double angle;
    auto good = rays(target, .055);
    ASSERT_TRUE(triangulate(good, x, angle));
    EXPECT_LT(norm(x - target), 1.e-9);
    EXPECT_FALSE(triangulate(rays(target, 0), x, angle));
    EXPECT_FALSE(triangulate(rays({0, 0, 300}, .055), x, angle));
    for (auto &r : good)
        r.direction = -r.direction;
    EXPECT_FALSE(triangulate(good, x, angle));
}
