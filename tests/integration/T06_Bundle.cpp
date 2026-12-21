#include "../Samples.hpp"
#include "solve/Bundle.hpp"
TEST(T06, Recover) {
    for (int m = 0; m < 4; m++)
        for (bool noise : {false, true}) {
            auto r = samples(m, noise);
            Job job;
            J log;
            auto s = solve(r, m, job, log);
            auto vs = training(r);
            double e = score(s, vs);
            std::cout << models[m] << " noise " << noise << " rms " << e << " " << s.k.params() << std::endl;
            ASSERT_LT(e, noise ? .40 : .01);
            EXPECT_TRUE(log.contains("stages"));
            auto ref = truth(m);
            J diff;
            for (int i = 0; i < ref.count(); i++) {
                auto d = abs(ref.a[i] - s.k.a[i]);
                diff[names[m][i]] = {d, d / abs(ref.a[i])};
            }
            double sum = 0;
            int n = 0;
            for (int y = 0; y < 800; y += 10)
                for (int x = 0; x < 1280; x += 10) {
                    V d;
                    P p;
                    if (ref.ray({double(x), double(y)}, d) && s.k.project(d, p)) {
                        n++;
                        sum += pow(norm(p - P(x, y)), 2);
                    }
                }
            std::cout << "abs_rel " << diff << " ray RMS " << sqrt(sum / n) << " valid " << n
                      << "/10240 seed " << log["initial"] << std::endl;
        }
}
TEST(T06, FailureAndLocks) {
    Job j;
    J l;
    auto r = samples(0);
    r.frames[0].uv[2].x += 25;
    r.options["estimate_k3_radtan"] = false;
    auto s = solve(r, 0, j, l);
    EXPECT_EQ(s.k.a[8], 0);
    EXPECT_LT(score(s, training(r)), 1);
    for (auto &f : r.frames)
        f.uv = r.frames[0].uv;
    EXPECT_THROW(solve(r, 0, j, l), std::exception);
    j.cancel = true;
    EXPECT_THROW(solve(r, 0, j, l), Cancelled);
}

TEST(T06, DegenerateViews) {
    Request r = samples(0);
    Job j;
    J log;
    for (size_t i = 0; i < r.frames.size(); i++)
        for (int n = 0; n < 54; n++)
            r.frames[i].uv[n] = {100. + 35 * (n % 9) + i * 7, 100. + 35 * (n / 9) + i * 3};
    EXPECT_THROW(solve(r, 0, j, log), std::exception);
    auto q = samples(2);
    for (auto &f : q.frames)
        for (int i = 9; i < 54; i++)
            f.excluded.insert(i);
    EXPECT_THROW(training(q), std::exception);
}
