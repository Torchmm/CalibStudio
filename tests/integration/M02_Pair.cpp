#include "../Samples.hpp"
#include "rig/TargetPose.hpp"
#include "rig/PairSolver.hpp"
using namespace studio;
namespace {
// Exact projection fixtures test transform direction and isolation. No fixture is linked into the
// application.
J fixture(int a, int b) {
    J rig = {{"manifest", {{"sensors", {"a", "b"}}}},
             {"association", "trigger"},
             {"target", {{"measured_feature_mm", 25}, {"kind", "aprilgrid"}}}};
    Pose relative({.03, -.04, .01}, {-.12, .006, .002});
    for (int i = 0; i < 30; i++) {
        Pose board({.38 * sin(i), .25 * cos(.6 * i), .14 * cos(.3 * i)},
                   {-.08 + .03 * cos(i), -.06, .68 + .015 * i});
        J group = {{"group_id", std::to_string(i)},
                   {"split", i < 24 ? "fit" : "holdout"},
                   {"eligible_for_fit", i < 24}};
        for (int side = 0; side < 2; side++) {
            auto k = truth(side ? b : a);
            string name = side ? "b" : "a";
            rig["profiles"][name] = {
                {"parameters", k.params()}, {"model", models[k.m]}, {"image_size", {1280, 800}}};
            auto rot = side ? relative.rot() * board.rot() : board.rot();
            auto t = side ? relative.rot() * board.t() + relative.t() : board.t();
            V rv;
            cv::Rodrigues(rot, rv);
            J obs = {
                {"sensor_id", name},
                {"frame_id", name + std::to_string(i)},
                {"usable_for_rig", true},
                {"selected", 0},
                {"pose_frame", "T_camera_board"},
                {"target_check", {{"usable_for_rig", true}}},
                {"candidates",
                 J::array({BoardFit{Pose(rv, t + V(.0003, 0, 0) * (side && i < 24)), .2, 48}.document()})}};
            for (int j = 0; j < 48; j++) {
                V x(.025 * (j % 8), .025 * (j / 8), 0);
                P uv;
                if (!k.project(rot * x + t, uv))
                    throw std::logic_error("invalid test projection");
                obs["points"].push_back({{"xyz_m", {x[0], x[1], x[2]}}, {"uv", {uv.x, uv.y}}, {"id", j}});
            }
            group["members"].push_back({{"sensor_id", name}, {"index", 2 * i + side}});
            rig["observations"].push_back(obs);
        }
        rig["groups"].push_back(group);
    }
    return rig;
}
} // namespace
TEST(M02, MixedModelsAndDirection) {
    Job job;
    for (auto m : {0, 2}) {
        auto result = solvePair(fixture(m, m + 1), false, 120., job);
        EXPECT_EQ(result["fit_groups"], 24);
        auto expected = Pose({.03, -.04, .01}, {-.12, .006, .002});
        EXPECT_NEAR(result["baseline_mm"].get<double>(), norm(expected.t()) * 1000, 1e-4);
        EXPECT_NEAR(result["baseline_delta_mm"].get<double>(), norm(expected.t()) * 1000 - 120, 1e-4);
        auto &d = result.at("directions");
        for (auto &side : d) {
            EXPECT_EQ(side.at("prediction").at("groups"), 6);
            EXPECT_LT(side.at("prediction").at("p95_px").get<double>(), 1e-4);
        }
        for (int i = 0; i < 3; i++)
            for (int j = 0; j < 4; j++)
                EXPECT_NEAR(d[0]["matrix"][i][j].get<double>(),
                            j == 3 ? expected.t()[i] : expected.rot()(i, j), 1e-6);
    }
}
TEST(M02, WithheldTargetCannotSteerPose) {
    Job job;
    auto rig = fixture(1, 3);
    auto ref = solvePair(rig, false, 0, job);
    auto &obs = rig["observations"][49];
    obs["selected"] = nullptr;
    auto other = solvePair(rig, false, 0, job);
    EXPECT_EQ(ref["directions"][0], other["directions"][0]);
    EXPECT_EQ(other["directions"][1]["prediction"]["groups"], 5);
    for (auto &point : obs["points"])
        point["uv"][0] = point["uv"][0].get<double>() + 19;
    other = solvePair(rig, false, 0, job);
    EXPECT_EQ(other["directions"][0]["matrix"], ref["directions"][0]["matrix"]);
    EXPECT_GT(other["directions"][0]["prediction"]["p95_px"].get<double>(), 18);
    rig["association"] = "dataset_pair";
    EXPECT_THROW(solvePair(rig, false, 0, job), std::invalid_argument);
    EXPECT_THROW(solvePair(rig, true, 120, job), std::invalid_argument);
    job.cancel = true;
    EXPECT_THROW(solvePair(rig, false, 0, job), Cancelled);
}
TEST(M02, RejectWeakGroupsAndOutliers) {
    Job job;
    auto rig = fixture(1, 3);
    auto &m = rig["observations"][1]["candidates"][0]["matrix"];
    m[0][3] = m[0][3].get<double>() + 0.35;
    auto r = solvePair(rig, false, 0, job);
    EXPECT_EQ(r["fit_groups"], 23);
    EXPECT_EQ(r["excluded"][0]["reason"], "inconsistent_relative_pose");
    EXPECT_TRUE(r["baseline_delta_mm"].is_null());
    for (auto &g : rig["groups"])
        if (g["split"] == "fit")
            g["eligible_for_fit"] = false;
    EXPECT_THROW(solvePair(rig, false, 0, job), std::invalid_argument);
    rig = fixture(0, 2);
    for (auto &g : rig["groups"])
        g["split"] = "fit";
    EXPECT_THROW(solvePair(rig, false, 0, job), std::invalid_argument);
    rig = fixture(0, 2);
    rig["groups"][24]["members"][0]["index"] = 0;
    EXPECT_THROW(solvePair(rig, false, 0, job), std::invalid_argument);
}
