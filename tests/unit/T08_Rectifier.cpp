#include "../Fixtures.hpp"
#include "imaging/Rectifier.hpp"
TEST(T08, InverseMap) {
    for (int m = 0; m < 4; m++) {
        auto k = truth(m);
        auto rect = rectifyMap(k, 1280, 800, 90, 0, 0, 300);
        EXPECT_EQ(rect.mask.at<uchar>(400, 640), 255);
        EXPECT_FALSE(rect.mask.at<uchar>(0, 0));
        auto t = rectifyMap(camera(models[m], J::parse(k.params().dump())), 1280, 800, 90, 0, 0, 300);
        EXPECT_EQ(cv::norm(t.xy, rect.xy, cv::NORM_INF), 0);
        EXPECT_EQ(cv::countNonZero(t.mask != rect.mask), 0);
    }
    Camera k{0, {320, 320, 319.5, 239.5}};
    auto a = rectifyMap(k, 640, 480);
    EXPECT_EQ(cv::countNonZero(a.mask), 640 * 480);
    for (int y = 0; y < 480; y++)
        for (int x = 0; x < 640; x++)
            ASSERT_EQ(a.xy.at<cv::Vec2f>(y, x), cv::Vec2f(x, y));
}
