#include "../RigFixture.hpp"
#include "export/RigIO.hpp"
#include "rig/RigBundle.hpp"
#include "validation/RigChecks.hpp"
using namespace studio;
using namespace rigtest;
TEST(M06, ReferenceAndRelativeExport) {
    Scene scene(3);
    scene.add({0, 1, 2}, 10);
    scene.add({0, 1, 2}, 4, "holdout");
    Job job;
    auto original = solveRig(scene.data, "cam0", false, {}, J::object(), job);
    auto summary = rigExport(original, "cam2", "cam1", "cam0");
    EXPECT_EQ(summary.at("reference"), "cam2");
    EXPECT_LT(norm(rig::decode(summary.at("poses").at("cam2")).t()), 1e-9);
    auto expected = rig::inverse(cameraFromRoot(1));
    auto pair = rig::decode(summary.at("pair").at("matrix"));
    EXPECT_LT(norm(expected.t() - pair.t()), 1e-6);
    EXPECT_LT(norm(expected.rot() - pair.rot()), 1e-6);
    auto rebased = changeReference(original, "cam2");
    auto before = checkRig(scene.data, original, "cam1", "cam0", 0, job);
    auto after = checkRig(scene.data, rebased, "cam1", "cam0", 0, job);
    EXPECT_FALSE(before.report.at("cycles").at(0).at("disjoint_groups").get<bool>());
    for (int i : {0, 1})
        EXPECT_NEAR(before.report.at("directions")[i].at("p95_px").get<double>(),
                    after.report.at("directions")[i].at("p95_px").get<double>(), 1e-6);
    EXPECT_THROW(changeReference(original, "absent"), std::invalid_argument);
}
TEST(M06, IndependentLoop) {
    Scene scene(3);
    scene.add({0, 1});
    scene.add({1, 2});
    scene.add({2, 0});
    Job job;
    auto result = solveRig(scene.data, "cam0", false, {}, J::object(), job);
    auto check = checkRig(scene.data, result, "cam0", "cam2", 0, job);
    EXPECT_TRUE(check.report.at("cycles").at(0).at("disjoint_groups").get<bool>());
    EXPECT_TRUE(check.report.at("directions")[0].at("p95_px").is_null());
}
