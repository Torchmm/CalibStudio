#include <gtest/gtest.h>
#include "vi/Allan.hpp"
#include <random>
using namespace studio;
using namespace mono;
TEST(D02_Allan, RecoverWhiteAndWalk) {
    Job job;
    for (int seed : {6, 37, 52}) {
        std::mt19937 gen(seed);
        std::normal_distribution<double> random;
        vector<double> x(262144);
        double dt = .01, bias = 0, N = .00012, K = .00008;
        for (auto &v : x) {
            bias += K * std::sqrt(dt) * random(gen);
            v = bias + N / std::sqrt(dt) * random(gen);
        }
        auto result = allanAxis(x, dt, job);
        auto &curve = result.at("curve");
        for (auto &p : curve) {
            size_t m = p.at("m");
            if (m > 3)
                break;
            double sum = 0;
            for (size_t i = 0; i + 2 * m <= x.size(); i++) {
                double d = 0;
                for (size_t j = 0; j < m; j++)
                    d += (x[i + j + m] - x[i + j]) / m;
                sum += d * d;
            }
            EXPECT_NEAR(p.at("sigma").get<double>(), std::sqrt(sum / (2 * (x.size() - 2 * m + 1))), 1e-12);
        }
        for (auto key : {"N", "K"})
            ASSERT_TRUE(result.at(key).is_object()) << key << " seed " << seed;
        EXPECT_NEAR(result["N"]["value"].get<double>(), N, .15 * N);
        EXPECT_NEAR(result["K"]["value"].get<double>(), K, .3 * K);
    }
}
TEST(D02_Allan, RejectInvalidWindows) {
    Job job;
    auto flat = allanAxis(vector<double>(20000, 1.0), .01, job);
    EXPECT_TRUE(flat["K"].is_null() && flat["N"].is_null());
    ImuChannel c;
    c.acceleration = true;
    c.info = {{"id", "one"}, {"sha256", "fixture"}};
    for (int i = 0; i < 20000; ++i) {
        ImuRow row;
        row.time = i * 10000000LL;
        row.accel = {0, 0, 9.81};
        row.gyro = {0, 0, std::sin(i * .01)};
        c.rows.push_back(row);
    }
    EXPECT_THROW(noiseReport(c, {{"end", 100}}, job), std::invalid_argument);
    EXPECT_THROW(noiseReport(c, J::object(), job), std::invalid_argument);
    for (auto &r : c.rows)
        r.gyro = {};
    c.rows[10].time += 5000000;
    EXPECT_THROW(noiseReport(c, J::object(), job), std::invalid_argument);
    c.rows[10].time -= 5000000;
    for (size_t i = 0; i < c.rows.size(); ++i)
        c.rows[i].temperature = 25 + i * .0002;
    EXPECT_THROW(noiseReport(c, J::object(), job), std::invalid_argument);
    job.cancel = true;
    EXPECT_THROW(allanAxis(vector<double>(10000, 0), .01, job), Cancelled);
}
