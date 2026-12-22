#include "Selection.hpp"
#include "Spline.hpp"
namespace studio::trajectory {
using namespace mono;
namespace {
struct Metrics {
    size_t count = 0;
    double gyro = 0, acc = 0;
    J report() const {
        if (!count || !std::isfinite(gyro + acc))
            throw std::invalid_argument("no usable dynamic intervals");
        return {{"samples", count},
                {"gyro_rms_rad_s", std::sqrt(gyro / count)},
                {"accel_rms_m_s2", std::sqrt(acc / count)}};
    }
};
struct Row {
    Ns time;
    Vec3 w, a;
};
struct Candidate {
    Ns step;
    Metrics fit, score;
    size_t knots = 0;
    void add(const vector<Row> &rows, Job &job) {
        // Exclude every fifth measurement from all interpolation and control initialization.
        vector<const Row *> train;
        for (size_t i = 0; i < rows.size(); ++i)
            if (i % 5 != 2)
                train.push_back(&rows[i]);
        Ns t0 = train.front()->time, end = train.back()->time;
        int controls = int(subtractNs(end, t0) / step) + 1;
        Spline s({addNs(t0, step), step, controls});
        knots += controls;
        size_t next = 1;
        auto interpolate = [&](Ns t) {
            while (next + 1 < train.size() && train[next]->time < t)
                ++next;
            auto &a = *train[next - 1], &b = *train[next];
            double u = secondsSince(t, a.time) / secondsSince(b.time, a.time);
            if (u < 0 || u > 1)
                throw std::logic_error("unsupported sensor query");
            return Row{t, (1 - u) * a.w + u * b.w, (1 - u) * a.a + u * b.a};
        };
        Vec3 g(0., 0., -9.80665);
        double h = step * 1.e-9;
        for (int i = 1; i < controls; ++i) {
            if (i % 1024 == 0)
                job.check();
            Ns t = addNs(t0, step * i);
            auto mid = interpolate(t - step / 2);
            s.q[i] = (s.q[i - 1] * expSO3<double>(h * mid.w)).normalized();
            if (i < controls - 1) {
                // The second difference of cubic controls gives acceleration at each knot.
                auto a = interpolate(t).a;
                s.p[i + 1] = 2 * s.p[i] - s.p[i - 1] + h * h * (s.q[i] * a + g);
            }
        }
        for (size_t i = 0; i < rows.size(); ++i) {
            auto &r = rows[i];
            if (subtractNs(r.time, t0) < 80000000 || subtractNs(end, r.time) < 120000000)
                continue;
            auto state = s.at(r.time);
            if (!state)
                throw std::logic_error("missing common spline support");
            auto &metrics = i % 5 == 2 ? score : fit;
            metrics.count++;
            metrics.gyro += (r.w - state->omega).squaredNorm();
            metrics.acc += (r.a - state->specific(g)).squaredNorm();
        }
    }
};
} // namespace
J compareKnots(const ImuChannel &channel, Job &job) {
    if (!channel.acceleration || channel.paired || channel.rows.size() < 10 ||
        !channel.info.at("median_ns").is_number())
        throw std::invalid_argument("six-axis source required");
    Ns gap = Ns(channel.info.at("median_ns").get<double>() * 1.5);
    vector<Ns> times;
    for (auto &r : channel.rows)
        times.push_back(r.time);
    auto spans = segments(times, gap);
    J report = {{"schema_version", 2},
                {"task", "trajectory_check"},
                {"sha256", channel.info.at("sha256")},
                {"split", "within each segment, zero-based i mod 5 == 2 scores only"},
                {"scope", "IMU interpolation cross-validation, no extrinsics, no absolute trajectory"},
                {"segments", J::array()}};
    std::array<Candidate, 3> choices = {Candidate{10000000}, Candidate{20000000}, Candidate{40000000}};
    size_t i = 0;
    for (auto span : spans) {
        vector<Row> rows;
        while (i < times.size() && times[i] <= span.last) {
            auto &r = channel.rows[i++];
            rows.push_back({r.time, {r.gyro[0], r.gyro[1], r.gyro[2]}, {r.accel[0], r.accel[1], r.accel[2]}});
        }
        auto duration = subtractNs(span.last, span.first);
        bool use = duration >= 400000000 && rows.size() >= 30;
        report["segments"].push_back(
            {{"first_ns", span.first}, {"last_ns", span.last}, {"samples", rows.size()}, {"used", use}});
        if (!use)
            continue;
        if (duration > 10000000000000LL)
            throw std::invalid_argument("select a shorter validation interval");
        for (auto &candidate : choices)
            candidate.add(rows, job);
    }
    for (auto &c : choices)
        report["candidates"].push_back({{"step_ms", c.step / 1000000},
                                        {"controls", c.knots},
                                        {"fit", c.fit.report()},
                                        {"score", c.score.report()}});
    return report;
}
} // namespace studio::trajectory
