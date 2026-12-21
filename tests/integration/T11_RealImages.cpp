#include "core/CalibrationService.hpp"
using namespace mono;
TEST(T11, RealImages) {
    for (string type : {"sample", "wide"}) {
        Request r;
        r.root = fs::path("../../data") / type;
        if (!fs::exists(r.root))
            GTEST_SKIP() << "BLOCKED_REAL_DATA";
        r.board.cols = type == "wide" ? 8 : 9;
        Job j;
        detect(r, j, {}, false);
        for (auto &f : r.frames)
            ASSERT_FALSE(f.cached);
        auto ids = type == "sample" ? vector<string>{models[0]} : models;
        auto set = calibrate(r, ids, "", j);
        for (auto &[id, a] : set.runs) {
            if (type == "wide" && id == models[0])
                continue;
            ASSERT_TRUE(a.ok()) << a.doc;
            ASSERT_EQ(a.doc["init_mode"], "auto");
            EXPECT_GT(a.doc["select"]["points"], 0);
        }
    }
}
