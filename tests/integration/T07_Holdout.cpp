#include "../Samples.hpp"
#include "eval/Metrics.hpp"
TEST(T07_Holdout, NoLeak) {
    for (int m = 0; m < 4; m++)
        for (bool noise : {false, true}) {
            auto r = samples(m, noise);
            Job j;
            J log;
            auto s = solve(r, m, j, log);
            auto fit = evaluate(s, r, "fit", j), h = evaluate(s, r, "holdout", j);
            EXPECT_EQ(h.summary["points"], 270);
            EXPECT_LT(h.summary["rms_px"].get<double>(), noise ? .60 : .05);
            std::cout << models[m] << " holdout " << h.summary["rms_px"] << std::endl;
            if (!noise) {
                r.frames.back().uv[0].x += 12;
                auto b = solve(r, m, j, log);
                EXPECT_EQ(b.k.params(), s.k.params());
                EXPECT_GT(evaluate(b, r, "holdout", j).summary["rms_px"], h.summary["rms_px"]);
            }
        }
}
