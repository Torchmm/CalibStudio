#include "../RigFixture.hpp"
#include "rig/StereoRectifier.hpp"
#include "validation/RigChecks.hpp"
#include "rig/RigBundle.hpp"
using namespace studio;
using namespace rigtest;
TEST(M05, PositiveDisparityAndDepth) {
    Job job;
    Pose t({.015, -.027, .04}, {-.13, .012, .005});
    auto left = truth(1), right = truth(3);
    auto rect = rectifyStereo(left, right, {1280, 800}, {1280, 800}, t, job);
    ASSERT_TRUE(rect.ready());
    EXPECT_GT(cv::countNonZero(rect.common), 10000);
    for (double z : {.6, 1.3, 4.}) {
        V point(.02, -.05, z);
        V a = rect.rotation[0].t() * point;
        P u, v;
        ASSERT_TRUE(left.project(a, u));
        ASSERT_TRUE(right.project(t.rot() * a + t.t(), v));
        auto x = rect.pixel(0, u), y = rect.pixel(1, v);
        ASSERT_TRUE(x && y);
        EXPECT_NEAR(x->y, y->y, 1e-6);
        EXPECT_GT(x->x - y->x, 0.);
        auto h = rect.Q * cv::Vec4d(x->x, x->y, x->x - y->x, 1.);
        for (int k = 0; k < 3; k++)
            EXPECT_NEAR(h[k] / h[3], point[k], 1e-6);
    }
}
TEST(M05, DisableDegenerateRectification) {
    Job job;
    auto k = truth(0);
    for (auto cam : {Pose({}, {0, 0, .1}), Pose({0, CV_PI, 0}, {.1, 0, 0}), Pose{}}) {
        auto rect = rectifyStereo(k, k, {1280, 800}, {1280, 800}, cam, job);
        EXPECT_FALSE(rect.ready());
        EXPECT_FALSE(rect.spec.contains("Q"));
    }
}
TEST(M05, ValidationUsesSourceOnly) {
    Job job;
    Scene s(3);
    s.add({0, 1, 2});
    s.add({0, 1, 2}, 4, "holdout");
    auto solution = solveRig(s.data, "cam1", false, {}, J::object(), job);
    auto result = checkRig(s.data, solution, "cam0", "cam2", 0, job);
    EXPECT_EQ(result.report.at("directions")[0].at("points"), 96);
    EXPECT_LT(result.report.at("directions")[0].at("p95_px").get<double>(), 1e-4);
    EXPECT_LT(result.report.at("vertical").at("p95_px").get<double>(), 1e-4);
    EXPECT_THROW(checkRig(s.data, solution, "cam2", "cam2", 0, job), std::invalid_argument);
    s.data["observations"][26]["selected"] = nullptr;
    EXPECT_THROW(checkRig(s.data, solution, "cam0", "cam2", 0, job), std::invalid_argument);
}
