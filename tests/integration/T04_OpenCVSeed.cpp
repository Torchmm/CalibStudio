#include "../Samples.hpp"
TEST(T04, Seeds) {
    for (int m : {0, 1}) {
        auto r = samples(m);
        auto views = training(r);
        Job j;
        J log;
        auto s = opencvSeed(views, m, r, j, log);
        ASSERT_FALSE(s.manual);
        ASSERT_GT(s.k.a[0], 0);
        ASSERT_EQ(s.poses.size(), 22);
        EXPECT_LT(score(s, views), .01);
        std::cout << log << "\n";
        views.resize(1);
        EXPECT_THROW(opencvSeed(views, m, r, j, log), std::exception);
    }
}
