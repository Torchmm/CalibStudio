#include "eval/Metrics.hpp"
using namespace mono;
TEST(T07_Metrics, Weighted) {
    EXPECT_DOUBLE_EQ(stats({3, 4, 0})["rms_px"].get<double>(), sqrt(25. / 3));
    EXPECT_TRUE(stats({})["rms_px"].is_null());
    Request r;
    r.w = 100;
    r.h = 60;
    Frame a, b;
    a.id = "a";
    a.uv = {{50, 30}};
    a.split = "fit";
    b = a;
    b.id = "b";
    b.uv = {{98, 30}};
    r.frames = {a, b};
    auto c = coverage(r);
    r.frames[1].enabled = false;
    EXPECT_LT(coverage(r)["fraction"], c["fraction"]);
}

TEST(T07_Metrics, RegionUsesObservedSubpixels) {
    Request r;
    r.w = 100;
    r.h = 60;
    r.measurement = {10, 5, 20, 15};
    std::map<string, Eval> results;
    results["fit"].points = {{"a", 0, -1, {10, 5}, {7, 5}, true, 0},
                             {"b", 1, -1, {29.9, 19.9}, {33.9, 19.9}, true, 0},
                             {"b", 2, -1, {30, 10}, {28, 10}, true, 0},
                             {"a", 3, -1, {12, 20}, {12, 19}, true, 0},
                             {"a", 4, -1, {11, 6}, {}, false, 0}};
    results.emplace("select", Eval{});
    auto roi = regionStats(r, results);
    EXPECT_EQ(roi.at("xywh"), J({10, 5, 20, 15}));
    auto fit = roi.at("fit");
    EXPECT_EQ(fit.at("input"), 3);
    EXPECT_EQ(fit.at("invalid"), 1);
    EXPECT_EQ(fit.at("points"), 2);
    EXPECT_EQ(fit.at("frames"), J({"a", "b"}));
    EXPECT_NEAR(fit.at("median").get<double>(), 3.5, 1e-12);
    EXPECT_NEAR(fit.at("rms_px").get<double>(), sqrt(12.5), 1e-12);
    EXPECT_NEAR(fit.at("p95").get<double>(), 4, 1e-12);
    EXPECT_NEAR(fit.at("max").get<double>(), 4, 1e-12);
    EXPECT_TRUE(roi.at("select").at("rms_px").is_null());
    EXPECT_FALSE(roi.contains("holdout"));
}
