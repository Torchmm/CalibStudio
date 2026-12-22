#include "lc/BoardExtractor.hpp"
using namespace studio;
using namespace mono;
namespace {
ScanInput scene(double wall, bool board) {
    ScanInput s;
    auto add = [&](V x, double reflect) {
        s.points.push_back({x, reflect, {}, {}, {}, {}, s.points.size()});
    };
    for (int j = -40; j <= 40; j++)
        for (int k = -30; k <= 30; k++)
            add({wall, j * .04, k * .04}, 90);
    if (board)
        for (int j = -10; j <= 10; j++)
            for (int k = -8; k <= 8; k++)
                add({3 + .002 * std::sin(k), j * .05, k * .05}, (j + k) % 2 ? 190 : 4);
    return s;
}
TEST(C01, FindFinitePlaneAndRejectWall) {
    Job job;
    auto r = lc::planes(scene(3.3, true), {1., .8}, 3., J::object(), job);
    ASSERT_TRUE(r.at("selected").is_number());
    auto &c = r.at("candidates").at(r.at("selected").get<int>());
    EXPECT_NEAR(c.at("d").get<double>(), 3., .004);
    EXPECT_LT(c.at("rms_m").get<double>(), .003);
    EXPECT_TRUE(lc::planes(scene(3.3, false), {1., .8}, 3., J::object(), job).at("selected").is_null());
    auto close = lc::planes(scene(3.01, true), {1., .8}, 3., J::object(), job);
    EXPECT_TRUE(close.at("selected").is_null());
}
TEST(C01, ThinAndAmbiguousOrAssisted) {
    Job job;
    auto s = scene(6., true);
    auto r = lc::planes(s, {1., .8}, 3., J{{"roi", {2., -1., -1., 4., 1., 1.}}}, job);
    ASSERT_TRUE(r.at("assisted").get<bool>());
    ASSERT_TRUE(r.at("selected").is_number());
    s.points.resize(8);
    auto sparse = lc::planes(s, {1., .8}, 3., J::object(), job);
    EXPECT_EQ(sparse.at("reason"), "sparse_roi");
}
} // namespace
TEST(C01, ReflectionsAndMissingInterior) {
    Job job;
    ScanInput s;
    for (int j = -20; j <= 20; j++)
        for (int k = -16; k <= 16; k++) {
            if (abs(k) < 14 && abs(j) < 18)
                continue;
            s.points.push_back({V(3., j * .025, k * .025), 255.});
        }
    auto report = lc::planes(s, {1., .8}, 3., J::object(), job);
    EXPECT_TRUE(report.at("selected").is_null());
    EXPECT_GT(report.at("rejections").value("uneven_returns", 0), 0);
    auto multi = scene(6., true);
    auto copy = multi.points;
    for (auto p : copy)
        if (p.xyz[0] < 4) {
            p.xyz[1] += 1.25;
            multi.points.push_back(p);
        }
    auto both = lc::planes(multi, {1., .8}, 3.125, J::object(), job);
    EXPECT_EQ(both.at("reason"), "ambiguous_planes");
    auto manual = lc::planes(multi, {1., .8}, 3.125, J{{"candidate", 1}}, job);
    EXPECT_TRUE(manual.at("assisted"));
    EXPECT_EQ(manual.at("selected"), 1);
}
