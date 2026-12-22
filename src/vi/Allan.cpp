#include "Allan.hpp"
#include <cmath>
namespace studio {
using namespace mono;
namespace {
struct Point {
    double tau, sigma;
    size_t m, pairs;
};
// A candidate must span two octaves. Estimate the coefficient at the
// theoretical slope only after the unconstrained log fit passes.
J fit(const vector<Point> &points, bool walk, double after) {
    const double target = walk ? .5 : -.5;
    J best = nullptr;
    double score = -1;
    for (size_t i = 0; i < points.size(); ++i) {
        if (points[i].tau <= after)
            continue;
        double xx = 0, xy = 0, yy = 0, sx = 0, sy = 0, lo = 1e300, hi = 0;
        for (size_t j = i; j < points.size(); ++j) {
            auto &p = points[j];
            if (!(p.sigma > 0))
                break;
            double x = std::log(p.tau), y = std::log(p.sigma), n = double(j - i + 1);
            double estimate = std::exp(y - target * x) * (walk ? std::sqrt(3.) : 1.);
            lo = std::min(lo, estimate);
            hi = std::max(hi, estimate);
            xx += x * x;
            xy += x * y;
            yy += y * y;
            sx += x;
            sy += y;
            double span = p.tau / points[i].tau;
            if (span < 4 || n < 7)
                continue;
            double vx = xx - sx * sx / n, vy = yy - sy * sy / n, cov = xy - sx * sy / n;
            if (vx <= 0 || vy <= 0)
                continue;
            double slope = cov / vx, r2 = cov * cov / (vx * vy);
            double error = std::abs(slope - target);
            if (error > .1 || r2 < .965 || hi > 1.5 * lo)
                continue;
            double merit = std::log(span) * (1 - 3 * error) * r2;
            if (merit <= score)
                continue;
            score = merit;
            best = {{"slope", slope},
                    {"r2", r2},
                    {"tau_s", {points[i].tau, p.tau}},
                    {"count", j - i + 1},
                    {"coefficient_range", {lo, hi}},
                    {"value", std::exp((sy - target * sx) / n) * (walk ? std::sqrt(3.) : 1.)}};
        }
    }
    return best;
}
} // namespace
J allanAxis(const vector<double> &values, double dt, Job &job) {
    job.check();
    if (values.size() < 4096 || !(dt > 0) || !std::isfinite(dt))
        throw std::invalid_argument("insufficient Allan support");
    vector<double> sums(values.size() + 1);
    for (size_t i = 0; i < values.size(); ++i) {
        sums[i + 1] = sums[i] + (values[i] - values.front());
        if (!std::isfinite(sums[i + 1]))
            throw std::invalid_argument("invalid Allan data");
    }
    vector<Point> points;
    J curve = J::array();
    for (int step = 0;; ++step) {
        job.check();
        size_t m = size_t(std::llround(std::exp2(step / 4.)));
        if (m > values.size() / 32)
            break;
        if (!points.empty() && m == points.back().m)
            continue;
        size_t count = values.size() - 2 * m + 1;
        double sum = 0;
        for (size_t i = 0; i < count; ++i) {
            double diff = (sums[i + 2 * m] - 2 * sums[i + m] + sums[i]) / m;
            sum += diff * diff;
        }
        double sigma = std::sqrt(sum / (2 * count));
        if (!std::isfinite(sigma))
            throw std::invalid_argument("Allan variance overflow");
        points.push_back({m * dt, sigma, m, count});
        curve.push_back({{"tau_s", m * dt},
                         {"m", m},
                         {"sigma", sigma},
                         {"pairs", count},
                         {"disjoint_pairs", values.size() / (2 * m)}});
    }
    J n = fit(points, false, 0), k = fit(points, true, n.is_null() ? 0 : n.at("tau_s").at(1).get<double>());
    return {{"curve", curve}, {"N", n}, {"K", k}};
}
} // namespace studio
