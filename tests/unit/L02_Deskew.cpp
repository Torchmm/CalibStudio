#include "li/Deskewer.hpp"
using namespace studio;
using namespace mono;
namespace {
TEST(L02, MovingWallAndIdentity) {
    trajectory::Spline path({0, 100000000, 9});
    li::Scan s{"s", 250000000};
    for (int i = 0; i < 100; i++) {
        Ns t = 200000000 + i * 1000000;
        s.points.push_back({V(4 - t * 1.e-9, .01 * i, .2), {}, 0, {}, t, t, size_t(i)});
    }
    Job job;
    auto fixed = li::deskew(s, path, {}, 0, job);
    for (auto &p : fixed)
        EXPECT_LT(norm(p.ref - p.raw.xyz), 1.e-10);
    for (int i = 0; i < 9; i++)
        path.p[i].x() = (i - 1) * .1;
    Pose mount({}, {.1, .02, .03});
    auto result = li::deskew(s, path, mount, 5000000, job);
    for (auto &p : result) {
        EXPECT_NEAR(p.ref[0], 3.75, 1e-9);
        EXPECT_NEAR(p.world[0], 4.105, 1e-9);
        EXPECT_EQ(p.raw.time, s.points[p.raw.index].time);
    }
    s.points[7].time.reset();
    EXPECT_THROW(li::deskew(s, path, mount, 0, job), std::invalid_argument);
}
TEST(L02, RejectSelfAndGrazing) {
    li::SurfelMap map({.3, .6});
    for (int frame = 1; frame <= 2; frame++)
        for (int i = 0; i < 20; i++)
            for (int j = 0; j < 20; j++)
                map.insert(frame, V(2., i * .01, j * .01));
    map.finish();
    auto p = V(2.01, .1, .1);
    EXPECT_FALSE(map.match(1, p, {}));
    EXPECT_FALSE(map.match(3, p, {2., .1, 3.}));
    auto c = map.match(3, p, {});
    ASSERT_TRUE(c);
    EXPECT_EQ(c->sources.size(), 2);
    EXPECT_NEAR(abs(c->normal.dot(p - c->center)), .01, 1.e-8);
}
} // namespace
