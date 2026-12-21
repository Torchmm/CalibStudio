#include "target/TargetRegistry.hpp"
using namespace studio;
using namespace mono;
namespace {
J spec(string type) {
    J j = {{"schema_version", 2},
           {"board_id", "plate1"},
           {"kind", type},
           {"rows", 5},
           {"cols", 6},
           {"feature_mm", 12.},
           {"measured_feature_mm", 11.88},
           {"measurement_source", "synthetic_test"},
           {"border_mm", 8.},
           {"face_offset_mm", -2.},
           {"thickness_mm", 4.}};
    if (type == "aprilgrid") {
        j["gap_ratio"] = .5;
        j["first_id"] = 5;
    }
    return j;
}
TEST(P06, AllPatternsAndScale) {
    for (string kind : {"aprilgrid", "charuco", "checkerboard", "circles", "asymmetric_circles"}) {
        SCOPED_TRACE(kind);
        auto t = Target::parse(spec(kind));
        auto board = drawTarget(t);
        EXPECT_NEAR(t.scale(), .99, 1e-12);
        EXPECT_EQ(Target::parse(t.config()).config(), t.config());
        auto result = detectTarget(t, board).data;
        ASSERT_EQ(result.at("points").size(), size_t(t.count())) << result.at("reason");
        EXPECT_EQ(result.at("usable_for_rig"), t.coded()) << result.at("reason");
        for (auto &p : result.at("points")) {
            auto pos = t.point(p.at("id"));
            EXPECT_NEAR(p.at("xyz_m").at(0).get<double>(), pos.x * .00099, 1e-12);
            EXPECT_NEAR(p.at("xyz_m").at(2).get<double>(), -.002, 1e-12);
        }
        cv::Mat spin;
        cv::rotate(board, spin, cv::ROTATE_90_CLOCKWISE);
        auto rotated = detectTarget(t, spin).data;
        EXPECT_EQ(rotated.at("points").size(), size_t(t.count())) << rotated.at("reason");
        EXPECT_EQ(rotated.at("usable_for_rig"), t.coded());
        cv::flip(board, spin, 1);
        EXPECT_FALSE(detectTarget(t, spin).data.at("usable_for_rig").get<bool>());
    }
}
TEST(P06, PartialAndDuplicateMarkers) {
    auto t = Target::parse(spec("aprilgrid"));
    auto board = drawTarget(t);
    board(cv::Rect(80, 80, 120, 120)).setTo(255);
    auto partial = detectTarget(t, board).data;
    EXPECT_EQ(partial.at("points").size(), 116u);
    EXPECT_TRUE(partial.at("partial").get<bool>());
    EXPECT_TRUE(partial.at("usable_for_rig").get<bool>());
    board(cv::Rect(260, 80, 120, 120)).copyTo(board(cv::Rect(80, 80, 120, 120)));
    auto dupe = detectTarget(t, board).data;
    EXPECT_EQ(dupe.at("reason"), "duplicate_marker");
    EXPECT_FALSE(dupe.at("usable_for_rig").get<bool>());
    auto ch = Target::parse(spec("charuco"));
    auto marked = drawTarget(ch);
    marked(cv::Rect(0, 0, 230, marked.rows)).setTo(255);
    auto cropped = detectTarget(ch, marked).data;
    EXPECT_TRUE(cropped.at("partial").get<bool>());
    EXPECT_TRUE(cropped.at("usable_for_rig").get<bool>());
}
TEST(P06, RejectInvalidTemplates) {
    for (auto key : {"gap_mm", "first_id", "thickness_mm", "cols", "measured_feature_mm", "rows"}) {
        auto j = spec("aprilgrid");
        j[key] = string(key) == "first_id" ? 586 : 0;
        EXPECT_THROW(Target::parse(j), std::invalid_argument);
    }
    auto bad = spec("charuco");
    bad["marker_mm"] = 13;
    EXPECT_THROW(Target::parse(bad), std::invalid_argument);
    auto unknown = spec("aprilgrid");
    unknown["dictionary"] = "unknown";
    EXPECT_THROW(Target::parse(unknown), std::invalid_argument);
    auto ids = spec("aprilgrid");
    ids["ids"] = {1, 1};
    EXPECT_THROW(Target::parse(ids), std::invalid_argument);
}
} // namespace
