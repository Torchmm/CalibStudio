#include "li/ScanOdometry.hpp"
using namespace studio;
using namespace mono;
namespace {
li::Scan room(Pose pose, int faces, int mode = 0) {
    li::Scan scan;
    for (int a = 0; a < faces; a++)
        for (int j = -36; j <= 36; j++)
            for (int k = -32; k <= 32; k++) {
                V p;
                p[a] = 3.5;
                p[(a + 1) % 3] = .08 * j;
                p[(a + 2) % 3] = .08 * k;
                if (mode && ((j * 57 + k * 31) % 7 == 0))
                    continue;
                scan.points.push_back({pose.rot().t() * (p - pose.t())});
            }
    return scan;
}
TEST(L01, MechanicalAndIrregularSampling) {
    Job job;
    Pose relative({.026, -.041, .03}, {.09, -.03, .07});
    for (int mode : {0, 1}) {
        auto r = li::registerScans(room({}, 3), room(relative, 3, mode), {}, job);
        ASSERT_TRUE(r.ok) << r.data;
        EXPECT_LT(norm(rig::logRotation(relative.rot() * r.pose.rot().t())), .0015);
        EXPECT_LT(norm(relative.t() - r.pose.t()), .005);
    }
}
TEST(L01, RejectCorridorWallAndMissingOverlap) {
    Job job;
    for (int faces : {1, 2})
        EXPECT_FALSE(li::registerScans(room({}, faces), room({}, faces), {}, job).ok);
    EXPECT_FALSE(li::registerScans(room({}, 3), room(Pose({}, {30, 30, 30}), 3), {}, job).ok);
}
} // namespace
