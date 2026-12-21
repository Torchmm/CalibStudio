#include "../Samples.hpp"
#include "solve/Bundle.hpp"
TEST(T06, MarginalCovarianceMatchesFullOpenCVJacobian) {
    Request r = samples(0, true);
    Job job;
    J log;
    auto s = solve(r, 0, job, log);
    ASSERT_TRUE(log.contains("uncertainty"));
    auto u = log.at("uncertainty");
    ASSERT_EQ(u.at("available"), true);
    ASSERT_EQ(u.at("order"), names[0]);
    ASSERT_EQ(u.at("dof"), 2235);
    auto views = training(r);
    cv::Mat jac = cv::Mat::zeros(2376, 141, CV_64F);
    double rss = 0;
    auto &a = s.k.a;
    cv::Matx33d K(a[0], 0, a[2], 0, a[1], a[3], 0, 0, 1);
    cv::Vec<double, 5> distortion(a[4], a[5], a[6], a[7], a[8]);
    int first = 0;
    for (int i = 0; i < int(views.size()); ++i) {
        auto &p = s.poses[i];
        vector<P> predicted;
        cv::Mat block;
        cv::projectPoints(views[i].x, V(p.a[0], p.a[1], p.a[2]), p.t(), K, distortion, predicted, block);
        auto rows = jac.rowRange(first, first + block.rows);
        block.colRange(6, 15).copyTo(rows.colRange(0, 9));
        block.colRange(0, 6).copyTo(rows.colRange(9 + 6 * i, 15 + 6 * i));
        for (int j = 0; j < int(predicted.size()); j++)
            rss += pow(norm(predicted[j] - views[i].p[j]), 2);
        first += block.rows;
    }
    cv::Mat inverse;
    cv::invert(jac, inverse, cv::DECOMP_SVD);
    auto top = inverse.rowRange(0, 9);
    cv::Mat ref = top * top.t() * (rss / 2235);
    for (int i = 0; i < 9; ++i) {
        EXPECT_NEAR(u.at("stddev").at(names[0][i]).get<double>(), sqrt(ref.at<double>(i, i)), 1e-7);
        for (int j = 0; j < 9; ++j)
            EXPECT_NEAR(u.at("covariance").at(i).at(j).get<double>(), ref.at<double>(i, j),
                        1e-6 * sqrt(ref.at<double>(i, i) * ref.at<double>(j, j)));
    }
}
TEST(T06, ConditionalOnFreeParameters) {
    Job job;
    J log;
    auto r = samples(3, true);
    r.options["locks"] = {"cx", "cy"};
    solve(r, 3, job, log);
    ASSERT_TRUE(log.contains("uncertainty"));
    auto u = log.at("uncertainty");
    EXPECT_EQ(u.at("order"), J({"fx", "fy", "alpha", "beta"}));
    EXPECT_EQ(u.at("dof"), 2240);
    EXPECT_FALSE(u.at("stddev").contains("cx"));
    EXPECT_EQ(u.at("covariance").size(), 4);
    r.options["locks"] = names[3];
    solve(r, 3, job, log);
    EXPECT_EQ(log.at("uncertainty").at("available"), false);
    EXPECT_TRUE(log.at("uncertainty").at("covariance").is_null());
}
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
    ASSERT_TRUE(l.contains("uncertainty"));
    EXPECT_EQ(l.at("uncertainty").at("available"), false);
    EXPECT_GT(l.at("uncertainty").at("downweighted"), 0);
    EXPECT_TRUE(l.at("uncertainty").at("covariance").is_null());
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
