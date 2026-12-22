#include "lc/LcSolver.hpp"
using namespace mono;
using namespace studio;
namespace {
Pose truth({.18, -.23, .05}, {.22, -.15, .08});
J fixture(double offset, bool parallel = false) {
    J groups = J::array();
    auto xyz = [](V x) -> J { return {x[0], x[1], x[2]}; };
    for (int i = 0; i < 16; i++) {
        auto r = Pose(parallel ? V() : V(.32 * (i % 4 - 1.5), .38 * (i / 4 - 1.5), .04 * i), {}).rot();
        V ctr(.18 * sin(i), .16 * cos(i), 2.4 + .11 * i), n = r * V(0, 0, -1);
        auto inv = rig::inverse(truth);
        V l = inv.rot() * n, u = inv.rot() * (ctr + offset * n) + inv.t();
        J pts = J::array();
        for (int a = -10; a <= 10; a++)
            for (int b = -8; b <= 8; b++)
                pts.push_back(xyz(u + inv.rot() * r * V(a * .05, b * .05, 0)));
        J c = {{"normal", xyz(l)}, {"d", -l.dot(u)}, {"center", xyz(u)},
               {"rms_m", .001},    {"coverage", 1.}, {"extent_m", {1., .8}}};
        groups.push_back({{"id", std::to_string(i)},
                          {"split", i < 13 ? "fit" : "holdout"},
                          {"reason", ""},
                          {"camera",
                           {{"normal", xyz(n)},
                            {"d", -n.dot(ctr)},
                            {"center", xyz(ctr)},
                            {"T_C_B", rig::matrix(Pose(rig::logRotation(r), ctr))}}},
                          {"lidar", {{"selected", 0}, {"assisted", false}, {"candidates", J::array({c})}}},
                          {"inliers", pts}});
    }
    return {
        {"task", "lc_extract"},
        {"groups", groups},
        {"extent_m", {1., .8}},
        {"request",
         {{"profile",
           {{"schema_version", 1}, {"model", "pinhole_radtan"},
            {"image_size", {1280, 960}},
            {"parameters", Camera{0, {550, 550, 640, 480}}.params()}}},
          {"surface", {{"thickness_mm", 30.}, {"signed_offset_mm", offset * 1000}, {"edge_sigma_px", 1.}}}}}};
}
TEST(C02, SignedSurfaceAndIndependentPoses) {
    Job job;
    for (double h : {-.02, 0., .02}) {
        auto d = fixture(h);
        auto &l = d["groups"][2]["lidar"]["candidates"][0];
        l["d"] = -l.at("d").get<double>();
        for (auto &x : l["normal"])
            x = -x.get<double>();
        d["groups"][3]["camera"]["center"] = {1., 2., 3.};
        auto out = lc::solve(d, job);
        auto pose = rig::decode(out.at("T_C_L"));
        EXPECT_LT(norm(pose.t() - truth.t()), .001);
        EXPECT_LT(norm(rig::logRotation(pose.rot() * truth.rot().t())), .1 * CV_PI / 180);
        EXPECT_EQ(out.at("fit_ids").size(), 12);
        EXPECT_EQ(out.at("flipped_normals"), 1);
        EXPECT_TRUE(out.at("delta_s").is_null());
        EXPECT_GT(out.at("edge_factors").get<int>(), 0);
        for (int i = 13; i < 16; i++)
            d["groups"][i]["inliers"] = J::array();
        EXPECT_EQ(out.at("T_C_L"), lc::solve(d, job).at("T_C_L"));
    }
}
TEST(C02, RejectParallelAndDiagnoseThickness) {
    Job job;
    EXPECT_THROW(lc::solve(fixture(.02, true), job), std::invalid_argument);
    auto d = fixture(.02);
    d["request"]["surface"]["signed_offset_mm"] = -20.;
    auto r = lc::solve(d, job);
    EXPECT_TRUE(r.at("surface").at("inconsistent").get<bool>());
    EXPECT_NEAR(r.at("surface").at("observed_offset_mm").get<double>(), 20., .01);
    d["request"]["surface"]["signed_offset_mm"] = 35.;
    EXPECT_THROW(lc::solve(d, job), std::invalid_argument);
}
} // namespace
