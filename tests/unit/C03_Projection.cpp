#include "lc/Projection.hpp"
using namespace mono;
using namespace studio;
TEST(C03, RayBufferFourModels) {
    Job job;
    for (int m = 0; m < 4; m++) {
        Camera k{m, {120, 120, 320, 240}};
        if (m == 2) {
            k.a[4] = .4;
            k.a[5] = .6;
        }
        if (m == 3) {
            k.a[4] = .6;
            k.a[5] = 1.;
        }
        vector<V> p = {{0, 0, 12}, {0, 0, 1}, {0, 0, -2}, {NAN, 0, 1}, {0, 0, 0}, {0, 0, 3}};
        auto r = lc::project(k, {640, 480}, p, job);
        EXPECT_EQ(r.visible.size(), 1);
        EXPECT_EQ(r.visible.front().index, 1);
        EXPECT_EQ(r.stats.at("invalid_domain"), 3);
        EXPECT_EQ(r.stats.at("occluded"), 2);
        auto mask = cv::Mat::zeros(480, 640, CV_8U);
        EXPECT_TRUE(lc::project(k, {640, 480}, p, job, mask).visible.empty());
        k.a[2] = -1;
        EXPECT_TRUE(lc::project(k, {640, 480}, p, job).visible.empty());
    }
    Camera ds{2, {90, 90, 320, 240, .4, .6}};
    EXPECT_EQ(lc::project(ds, {640, 480}, {{1., 0., -.1}}, job).visible.size(), 1);
}
TEST(C03, FisheyeFold) {
    Camera k{1, {50, 50, 320, 240, -1.}};
    Job job;
    EXPECT_TRUE(lc::project(k, {640, 480}, {{3, 0, 1}}, job).visible.empty());
}
