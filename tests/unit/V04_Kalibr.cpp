#include "export/KalibrIO.hpp"
#include "rig/RigGeometry.hpp"
using namespace mono;
using namespace studio;
TEST(V04, CameraModelAndSignedTime) {
    for (int m = 0; m < 4; m++) {
        Camera k;
        k.m = m;
        k.a = {400, 410, 310, 230, .12, .24, .003, -.005, 0};
        if (m == 3)
            k.a[5] = 1.2;
        Pose ic({.12, .03, .04}, {.11, -.09, .14});
        auto d = kalibr::exportCamera(k, 640, 480, ic, -9.5);
        EXPECT_NEAR(d.at("timeshift_cam_imu").get<double>(), -.0095, 1.e-12);
        auto c = kalibr::parseCamera(d);
        EXPECT_EQ(c.m, k.m);
        P before, after;
        V x(.25, .3, 1.);
        ASSERT_TRUE(k.project(x, before) && c.project(x, after));
        EXPECT_LT(norm(before - after), 1.e-10);
        EXPECT_LT(norm(rig::inverse(rig::decode(d.at("T_cam_imu"))).t() - ic.t()), 1.e-10);
        if (m == 0) {
            k.a[8] = .01;
            EXPECT_THROW(kalibr::exportCamera(k, 640, 480, ic, -9.5), std::invalid_argument);
        }
        d["distortion_coeffs"].push_back(0);
        EXPECT_THROW(kalibr::parseCamera(d), std::invalid_argument);
    }
}
