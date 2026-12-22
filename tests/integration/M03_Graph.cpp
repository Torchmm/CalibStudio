#include "../RigFixture.hpp"
#include "rig/RigInitializer.hpp"
using namespace studio;
using namespace rigtest;
TEST(M03, ChainCutAndRedundancy) {
    Scene s(4);
    s.add({0, 1});
    s.add({2, 3});
    s.add({1, 2});
    s.add({0, 3}, 4, "holdout");
    Job job;
    auto g = initializeRig(s.data, "cam0", false, {}, job);
    EXPECT_EQ(g.at("components"), 1);
    EXPECT_EQ(g.at("cycles"), 0);
    EXPECT_EQ(g.at("bridges"), 3);
    EXPECT_EQ(g.at("fit_groups"), 24);
    EXPECT_EQ(g.at("nodes").at("cam3").at("path").size(), 4);
    auto p = rig::decode(g.at("nodes").at("cam3").at("matrix"));
    auto c = cameraFromRoot(3);
    EXPECT_LT(norm(p.rot() * c.rot() - R::eye()), 1e-8);
    EXPECT_LT(norm(p.rot() * c.t() + p.t()), 1e-8);
    rig::Options opts;
    opts.ignore.insert({"cam1", "cam2"});
    auto cut = initializeRig(s.data, "cam0", false, opts, job);
    EXPECT_EQ(cut.at("components"), 2);
    EXPECT_TRUE(cut.at("nodes").at("cam3").at("matrix").is_null());
    EXPECT_EQ(cut.at("fit_groups"), 24);
    s.add({0, 3}, 4);
    auto ring = initializeRig(s.data, "cam3", false, {}, job);
    EXPECT_EQ(ring.at("bridges"), 0);
    EXPECT_EQ(ring.at("cycles"), 1);
    EXPECT_EQ(ring.at("nodes").at("cam0").at("path").size(), 4);
    EXPECT_EQ(initializeRig(s.data, "cam0", false, opts, job).at("bridges"), 3);
}
TEST(M03, SingleObservationOutlierAndWeakEvidence) {
    Scene s(4);
    s.add({0, 1, 2}, 8);
    s.add({1, 3}, 2);
    s.data["observations"][0]["candidates"][0]["matrix"][0][3] = 2.;
    Job job;
    auto g = initializeRig(s.data, "cam2", false, {}, job);
    EXPECT_EQ(g.at("fit_groups"), 10);
    EXPECT_EQ(g.at("cycles"), 1);
    EXPECT_EQ(g.at("components"), 2);
    EXPECT_TRUE(g.at("nodes").at("cam3").at("matrix").is_null());
    int rejected = 0;
    for (auto &e : g.at("edges"))
        rejected += int(e.at("outliers").size());
    EXPECT_EQ(rejected, 2);
    rig::Options opts;
    opts.remove.insert(0);
    g = initializeRig(s.data, "cam2", false, opts, job);
    EXPECT_EQ(g.at("removed_points"), 24);
    EXPECT_EQ(g.at("fit_groups"), 10);
    EXPECT_THROW(initializeRig(s.data, "ghost", false, {}, job), std::invalid_argument);
    job.cancel = true;
    EXPECT_THROW(initializeRig(s.data, "cam1", false, {}, job), Cancelled);
}
