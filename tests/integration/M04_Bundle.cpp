#include "../RigFixture.hpp"
#include "rig/RigBundle.hpp"
using namespace studio;
using namespace rigtest;
TEST(M04, FiveCamerasChangingGauge) {
    Scene s(5);
    for (int i = 0; i < 4; i++)
        s.add({i, i + 1}, 8, "fit", .00025);
    s.add({0, 1, 2}, 6, "fit", .00025);
    s.add({0, 1, 2}, 3, "holdout");
    Job job;
    auto result = solveRig(s.data, "cam0", false, {}, J::object(), job);
    auto second = solveRig(s.data, "cam4", false, {}, J::object(), job);
    EXPECT_EQ(result.at("boards").size(), 38);
    EXPECT_EQ(result.at("pixels"), (32 * 2 + 6 * 3) * 24);
    EXPECT_EQ(result.at("data_information").at("rank"), 24);
    EXPECT_EQ(result.at("data_information").at("dimension"), 24);
    for (int i = 0; i < 5; i++)
        for (int j = 0; j < 5; j++) {
            auto test = [&](const J &r) {
                return rig::compose(rig::inverse(rig::decode(r.at("poses").at(id(i)))),
                                    rig::decode(r.at("poses").at(id(j))));
            };
            auto a = test(result), b = test(second),
                 truth = rig::compose(cameraFromRoot(i), rig::inverse(cameraFromRoot(j)));
            EXPECT_LT(norm(a.rot() - truth.rot()), 1e-5);
            EXPECT_LT(norm(a.t() - truth.t()), 1e-5);
            EXPECT_LT(norm(a.rot() - b.rot()), 1e-5);
            EXPECT_LT(norm(a.t() - b.t()), 1e-5);
        }
}
TEST(M04, LockPriorAndDisconnected) {
    Scene s(3);
    s.add({0, 1, 2}, 12);
    Job job;
    auto &params = s.data["profiles"]["cam1"]["parameters"];
    auto original = params;
    params["fx"] = params.at("fx").get<double>() + 1.0;
    J prior = {{"cam1", {{"fx", {{"sigma", 10.}, {"source", "separate capture"}}}}}};
    auto result = solveRig(s.data, "cam1", false, {}, prior, job);
    auto &k = result.at("profiles").at("cam1").at("parameters");
    EXPECT_NEAR(k.at("fx").get<double>(), original.at("fx").get<double>(), .2);
    EXPECT_EQ(k.at("fy"), original.at("fy"));
    EXPECT_EQ(result.at("data_information").at("dimension"), 13);
    prior["cam1"]["fx"]["sigma"] = 0;
    EXPECT_THROW(solveRig(s.data, "cam1", false, {}, prior, job), std::invalid_argument);
    rig::Options o;
    o.ignore = {{"cam0", "cam1"}, {"cam0", "cam2"}};
    EXPECT_THROW(solveRig(s.data, "cam1", false, o, J::object(), job), std::invalid_argument);
    job.cancel = true;
    EXPECT_THROW(solveRig(s.data, "cam1", false, {}, J::object(), job), Cancelled);
}
