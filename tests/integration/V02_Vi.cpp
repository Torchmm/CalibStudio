#include "../ViScenario.hpp"
namespace {
TEST(V02, RecoverFromRawCorners) {
    for (bool fixed : {false, true}) {
        auto out = trial(false, fixed);
        ASSERT_TRUE(out.at("usable").get<bool>()) << out.at("status");
        auto estimate = rig::decode(out.at("T_I_C"));
        EXPECT_LT(norm(estimate.t() - ic.t()), .005);
        EXPECT_LT(norm(rig::logRotation(estimate.rot() * ic.rot().t())), .004);
        EXPECT_NEAR(out.at("delta_ms").get<double>(), 7.5, fixed ? 1.e-10 : .3);
        EXPECT_LT(out.at("holdout").at("rms_px").get<double>(), .35);
    }
}
TEST(V02, PureRotationWarning) {
    auto out = trial(true, false);
    EXPECT_FALSE(out.at("lever_verified").get<bool>());
}
} // namespace
