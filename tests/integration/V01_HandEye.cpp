#include "vi/HandEyeSeed.hpp"
#include "time/Diagnostics.hpp"
#include "rig/RigGeometry.hpp"
namespace {
using namespace studio;
using namespace mono;
const R ic = Pose(V(.36, -.12, -.54), {}).rot();
J runMotion(double delay, bool single = false, bool saturate = false, bool moving = false) {
    ImuChannel imu;
    imu.gyroLimit = saturate ? .4 : 10.;
    imu.acceleration = true;
    imu.info = {{"id", "imu"}, {"sha256", "unit"}};
    VisualMotion camera;
    Job job;
    auto rate = [&](double t) {
        V a(.85 * std::sin(4. * t * t) + .45 * std::sin(11. * t), .8 * std::cos(8.1 * t),
            1.2 * std::sin(4. * t));
        return single ? V(0, 0, a[0]) : a;
    };
    for (int i = 0; i <= 3200; i++) {
        ImuRow r;
        r.time = 2000000LL * i;
        r.gyro = rate(.002 * i);
        r.accel = {0, 0, 9.81};
        imu.rows.push_back(r);
    }
    for (int i = 1; i < 320; i++) {
        R b = R::eye();
        for (int k = 0; k < 20; k++) {
            double t = i * .02 + delay + .001 * (k + .5);
            b = b * Pose(rate(t) * .001, {}).rot();
        }
        V v = ic.t() * rig::logRotation(b) / .02;
        if (moving)
            v += V(.85 * std::sin(i * 5.), .5 * std::cos(i * 3.), 0.);
        camera.rates.push_back({20000000LL * i, 20000000LL * (i + 1), v});
    }
    diagnose(imu, job);
    auto lag = searchLag(imu, camera, J::object(), job);
    return vi::align(lag, imu, job);
}
TEST(V01, CrossAxisSignedTimeAndRotation) {
    for (double dt : {.0123, -.0098}) {
        auto out = runMotion(dt);
        ASSERT_TRUE(out.at("usable").get<bool>()) << out.dump();
        EXPECT_NEAR(out.at("delta_ms").get<double>(), dt * 1000, .2);
        R estimated;
        for (int i = 0; i < 3; i++)
            for (int j = 0; j < 3; j++)
                estimated(i, j) = out.at("R_I_C")[i][j];
        EXPECT_LT(norm(rig::logRotation(estimated * ic.t())), .002);
        EXPECT_LT(out.at("holdout").at("rms_rad_s").get<double>(), .003);
    }
}
TEST(V01, RejectSingleAxisClippedAndInconsistentMotion) {
    auto weak = runMotion(.006, true);
    EXPECT_FALSE(weak.at("usable").get<bool>());
    EXPECT_TRUE(weak.at("R_I_C").is_null());
    auto clip = runMotion(.01, false, true);
    EXPECT_FALSE(clip.at("usable").get<bool>());
    EXPECT_EQ(clip.at("reason"), "saturation");
    auto moved = runMotion(.01, false, false, true);
    EXPECT_FALSE(moved.at("usable").get<bool>());
}
} // namespace
