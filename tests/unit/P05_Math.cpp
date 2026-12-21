#include "core/FrameGraph.hpp"
#include "time/ClockMap.hpp"
using namespace studio;
using namespace Eigen;
namespace {
const FrameId I("imu"), R("rig"), C("cam"), L("lidar");
SE3d pose(FrameId a, FrameId b, Vector3d axis, double angle, Vector3d t) {
    return SE3d(a, b, Quaterniond(AngleAxisd(angle, axis.normalized())), t);
}
TEST(P05, ChangeReferenceAndCompose) {
    auto ir = pose(I, R, {1, 2, 3}, .7, {.12, .23, .34});
    auto rc = pose(R, C, {0, 0, 1}, -.43, {.04, -.3, .2});
    auto il = pose(I, L, {3, 1, 0}, 1.4, {.05, -.21, .03});
    auto ic = ir * rc;
    auto cl = ic.inverse() * il;
    EXPECT_THROW((void)(rc * ir), std::invalid_argument);
    EXPECT_THROW(ic.angleTo(cl), std::invalid_argument);
    FrameGraph g;
    g.add(ir);
    g.add(il);
    g.add(rc);
    g.add(cl);
    Vector3d p{-.2, 1.5, 2.9};
    EXPECT_LT((cl.inverse().apply(cl.apply(p)) - p).norm(), 1e-12);
    for (auto ref : {I, R, C, L}) {
        auto v = g.relativeTo(ref);
        auto relative = v.at(C).inverse() * v.at(L);
        EXPECT_LT(relative.angleTo(cl), 1e-12);
        EXPECT_LT((relative.apply(p) - cl.apply(p)).norm(), 1e-12);
    }
    g.add(pose(C, L, {1, 0, 0}, .5, {1, 2, 3}));
    EXPECT_THROW(g.relativeTo(R), std::invalid_argument);
}
TEST(P05, RejectBadRotations) {
    Matrix4d m = Matrix4d::Identity();
    m(0, 1) = .01;
    EXPECT_THROW(SE3d::fromMatrix(I, C, m), std::invalid_argument);
    m(0, 1) = 0;
    m(2, 2) = -1;
    EXPECT_THROW(SE3d::fromMatrix(I, C, m), std::invalid_argument);
    m(2, 2) = 1;
    m(3, 3) = 0;
    EXPECT_THROW(SE3d::fromMatrix(I, C, m), std::invalid_argument);
    EXPECT_THROW(SE3d(I, C, Quaterniond(2, 0, 0, 0), Vector3d::Zero()), std::invalid_argument);
    EXPECT_THROW(SE3d(I, C, Quaterniond::Identity(), Vector3d(NAN, 0, 0)), std::invalid_argument);
}
TEST(P05, ExactUnitsAndBounds) {
    EXPECT_DOUBLE_EQ(lengthScale("mm") * 1200, 1.2);
    EXPECT_NEAR(angularRateScale("deg/s") * 180, std::acos(-1.), 1e-15);
    EXPECT_DOUBLE_EQ(accelerationScale("g"), 9.80665);
    EXPECT_THROW(angularRateScale("deg"), std::invalid_argument);
    EXPECT_THROW(accelerationScale("m/s"), std::invalid_argument);
    EXPECT_EQ(parseTime("-0.000001", "ms"), -1);
    EXPECT_EQ(parseTime("1700000001.000000003", "s"), 1700000001000000003LL);
    EXPECT_EQ(parseTime("-9223372036854775808"), INT64_MIN);
    EXPECT_EQ(parseTime("9223372036854775807"), INT64_MAX);
    EXPECT_DOUBLE_EQ(secondsSince(1700000001000000003LL, 1700000001000000002LL), 1e-9);
    for (auto bad : {"0.01", "9223372036854775808", "1e6", "--1", "1 ", "", "-"})
        EXPECT_THROW(parseTime(bad), std::invalid_argument);
    EXPECT_THROW(parseTime("10", "min"), std::invalid_argument);
    EXPECT_THROW(subtractNs(INT64_MAX, -1), std::overflow_error);
    EXPECT_THROW(addNs(INT64_MIN, -1), std::overflow_error);
}
TEST(P05, AnchorDriftAndClockReset) {
    constexpr Ns origin = 1700000001000000000LL;
    ClockMap map({"imu"});
    Segment s{{"cam"}, "boot-A", "trigger"};
    s.anchor = origin;
    s.first = origin - 1000000000;
    s.last = origin + 1000000000;
    s.driftPpb = 25350;
    EXPECT_THROW(map.add(s), std::invalid_argument);
    s.driftVerified = true;
    map.add(s);
    EXPECT_THROW(map.add(s), std::invalid_argument);
    Stamp t{{"cam"}, "boot-A"};
    t.meaning = TimeMeaning::Instant;
    t.raw = s.first;
    EXPECT_EQ(map.map(t).drift, -25350);
    t.raw = s.last;
    auto m = map.map(t);
    EXPECT_EQ(m.drift, 25350);
    EXPECT_EQ(map.toRaw(t.clock, t.segment, m.reference), *t.raw);
    t.raw = *s.last + 1;
    EXPECT_THROW(map.map(t), std::invalid_argument);
    t.segment = "boot-B";
    t.raw = 0;
    EXPECT_THROW(map.map(t), std::invalid_argument);
    Segment b{{"cam"}, "boot-B", "trigger"};
    b.epochOffset = origin;
    map.add(b);
    EXPECT_EQ(map.map(t).reference, origin);
    b.clock = {"imu"};
    EXPECT_THROW(map.add(b), std::invalid_argument);
    SegmentTracker tracker;
    EXPECT_EQ(tracker.observe(30, 11), 0u);
    EXPECT_EQ(tracker.observe(50, {}), 0u);
    EXPECT_EQ(tracker.observe(60, 1), 1u);
    EXPECT_EQ(tracker.observe(2, 2), 2u);
    EXPECT_EQ(tracker.observe(4, 3, true), 3u);
}
TEST(P05, RejectSkippedAndAmbiguousInverseTicks) {
    ClockMap map({"imu"});
    Segment s{{"cam"}, "fast", "test"};
    s.driftPpb = 1000000;
    s.driftVerified = true;
    map.add(s);
    EXPECT_THROW(map.toRaw(s.clock, s.id, 500), std::invalid_argument);
    s.id = "slow";
    s.driftPpb = -1000000;
    map.add(s);
    EXPECT_THROW(map.toRaw(s.clock, s.id, 499), std::invalid_argument);
}
TEST(P05, InjectionAndExposureCorrection) {
    ClockMap map({"imu"});
    Segment s{{"cam"}, "first", "trigger"};
    s.residual = 2000000;
    map.add(s);
    Stamp t{{"cam"}, "first"};
    t.raw = 0;
    t.exposure = 4000000;
    t.meaning = TimeMeaning::ExposureEnd;
    EXPECT_EQ(map.map(t).reference, 0);
    t.midpointApplied = true;
    EXPECT_THROW(map.map(t), std::invalid_argument);
    t.meaning = TimeMeaning::ExposureMid;
    EXPECT_EQ(map.map(t).reference, 2000000);
    s.id = "shifted";
    s.residual -= 5000000;
    map.add(s);
    t.segment = s.id;
    t.raw = 5000000;
    EXPECT_EQ(map.map(t).reference, 2000000);
    t.compensated = true;
    EXPECT_THROW(map.map(t), std::invalid_argument);
}
} // namespace
