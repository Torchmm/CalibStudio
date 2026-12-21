#include "../Samples.hpp"
#include "rig/TargetPose.hpp"
#include "rig/GroupBuilder.hpp"
using namespace studio;

TEST(M01, FourModelsAndBoardOffset) {
    Job job;
    for (int m = 0; m < 4; m++) {
        auto k = truth(m);
        auto input = samples(m);
        for (auto &frame : input.frames) {
            auto v = view(frame, input.board);
            for (auto &p : v.x)
                p[2] = .003;
            auto result = estimateBoardPose(k, input.w, input.h, v, job);
            ASSERT_FALSE(result.empty()) << models[m] << frame.id;
            EXPECT_LT(result.front().rms, 1e-4);
            for (size_t i = 0; i < v.x.size(); i++) {
                P pred;
                auto &pose = result.front().pose;
                ASSERT_TRUE(k.project(pose.rot() * v.x[i] + pose.t(), pred));
                EXPECT_LT(norm(pred - v.p[i]), 1e-3);
            }
        }
    }
}
TEST(M01, DegenerateAndSparse) {
    Job job;
    auto k = truth(0);
    auto v = view(samples(0).frames.front(), BoardSpec{});
    for (auto &p : v.x)
        p[1] = 0;
    EXPECT_TRUE(estimateBoardPose(k, 1280, 800, v, job).empty());
    v.x.resize(5);
    v.p.resize(5);
    EXPECT_TRUE(estimateBoardPose(k, 1280, 800, v, job).empty());
}
TEST(M01, CancelBeforeMatching) {
    Job job;
    job.cancel = true;
    J cfg = {{"schema_version", 2},
             {"association", "trigger"},
             {"sensors", {"a", "b"}},
             {"frames", J::array({J::object()})}};
    EXPECT_THROW(buildGroups(cfg, job), Cancelled);
}
