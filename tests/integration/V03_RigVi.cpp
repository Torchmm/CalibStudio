#include "../ViScenario.hpp"
TEST(V03, OneVersusFourDirect) {
    for (int mode : {1, 2}) {
        auto d = trial(false, false, mode);
        ASSERT_TRUE(d.contains("cameras"));
        ASSERT_TRUE(d.at("usable").get<bool>());
        EXPECT_EQ(d.at("direct_count"), mode == 1 ? 1 : 4);
        auto root = rig::decode(d.at("T_I_R"));
        for (int c = 1; c <= 3; c++) {
            auto &row = d.at("cameras").at("cam" + std::to_string(c));
            auto relative = rig::compose(rig::inverse(root), rig::decode(row.at("T_I_C")));
            EXPECT_LT(norm(relative.t() - V(.03 * c, 0, 0)), 1.e-9);
            EXPECT_EQ(row.at("direct"), mode == 2);
            if (c < 3)
                EXPECT_EQ(row.at("delta_ms"), d.at("delta_ms"));
            else if (mode == 2)
                EXPECT_NEAR(row.at("delta_ms").get<double>(), -2.5, .3);
            else
                EXPECT_TRUE(row.at("delta_ms").is_null());
            if (mode == 2)
                EXPECT_GT(row.at("fit_points").get<int>(), 500);
        }
    }
}
