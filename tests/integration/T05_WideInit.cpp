#include "../Samples.hpp"
#include "solve/Wide.hpp"
TEST(T05, Cold) {
    for (int m : {2, 3})
        for (bool fish : {false, true}) {
            auto r = samples(m);
            Job j;
            auto v = training(r);
            J log;
            auto s = initialize(v, m, r, j, log, fish);
            ASSERT_FALSE(s.empty()) << log;
            EXPECT_EQ(s.front().k.m, m);
            EXPECT_EQ(s.front().poses.size(), 22);
            EXPECT_TRUE(std::isfinite(score(s.front(), v)));
            std::cout << log << "\n";
        }
}
TEST(T05, CompareAfterShortRefinement) {
    auto r = samples(2, true);
    Job j;
    J log;
    auto s = initialize(training(r), 2, r, j, log, false);
    EXPECT_GE(std::count_if(log.begin(), log.end(), [](const J &v) { return v.contains("short_cost"); }), 3);
}
