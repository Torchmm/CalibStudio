#include "LagSearch.hpp"
#include "time/Diagnostics.hpp"
#include "core/CalibrationService.hpp"
#include "io/PublishDirectory.hpp"
#include <cmath>
#include <sstream>
#include <iomanip>
namespace studio {
using namespace mono;
namespace {
void require(bool ok, string reason) {
    if (!ok)
        throw std::invalid_argument(reason);
}
J xyz(V v) {
    return J::array({v[0], v[1], v[2]});
}
struct Signal {
    const vector<ImuRow> &rows;
    vector<V> prefix;
    vector<size_t> segment;
    V bias{};
    bool stationary = false;
    explicit Signal(const ImuChannel &c) : rows(c.rows), prefix(rows.size()), segment(rows.size()) {
        require(rows.size() > 2 && c.info.contains("median_ns") && c.info.at("median_ns").is_number(),
                "insufficient gyro timing");
        double maxGap = c.info.at("median_ns").get<double>() * 1.5;
        for (size_t i = 1; i < rows.size(); ++i) {
            auto d = subtractNs(rows[i].time, rows[i - 1].time);
            require(d > 0, "split resets or duplicate IMU samples first");
            segment[i] = segment[i - 1] + (d > maxGap);
            if (segment[i] == segment[i - 1])
                prefix[i] = prefix[i - 1] + (rows[i].gyro + rows[i - 1].gyro) * (.5e-9 * d);
        }
        if (!c.acceleration || c.paired)
            return;
        size_t n = 1;
        V avg = rows[0].gyro, acc = rows[0].accel;
        while (n < rows.size() && !segment[n] && secondsSince(rows[n].time, rows[0].time) <= .5) {
            avg += rows[n].gyro;
            acc += rows[n].accel;
            ++n;
        }
        if (n < 15 || secondsSince(rows[n - 1].time, rows.front().time) < .4)
            return;
        avg /= double(n);
        acc /= double(n);
        if (norm(avg) > .12 || std::abs(norm(acc) - 9.80665) > .5)
            return;
        for (size_t i = 0; i < n; i++)
            if (norm(rows[i].gyro - avg) > .025 || norm(rows[i].accel - acc) > .3)
                return;
        stationary = true;
        bias = avg;
    }
    size_t left(Ns t) const {
        return size_t(std::upper_bound(rows.begin(), rows.end(), t,
                                       [](Ns stamp, const ImuRow &r) { return stamp < r.time; }) -
                      rows.begin() - 1);
    }
    bool covers(Ns a, Ns b) const {
        if (a < rows.front().time || b > rows.back().time)
            return false;
        auto i = left(a), j = left(b);
        if (rows[j].time != b)
            ++j;
        return segment[i] == segment[j];
    }
    V at(Ns t, bool integral) const {
        auto i = left(t);
        auto &p = rows[i];
        if (t == p.time)
            return integral ? prefix[i] : p.gyro;
        auto &q = rows[i + 1];
        double dt = secondsSince(t, p.time);
        auto value = p.gyro + (q.gyro - p.gyro) * (dt / secondsSince(q.time, p.time));
        return integral ? prefix[i] + (value + p.gyro) * (.5 * dt) : value;
    }
    V predict(const MotionRate &r, Ns shift) const {
        auto a = addNs(r.begin, shift), b = addNs(r.end, shift);
        return (a == b ? at(a, false) : (at(b, true) - at(a, true)) / secondsSince(b, a)) - bias;
    }
};
struct Score {
    double corr = 0, rms = 0, excitation = 0;
    size_t n = 0;
    J data() const { return {{"score", corr}, {"rms", rms}, {"samples", n}, {"excitation", excitation}}; }
};
struct Search {
    const Signal &signal;
    bool paired;
    vector<MotionRate> samples;
    Job &job;
    Ns low, high;
    Score score(Ns shift, size_t start, size_t end) const {
        V x{}, y{};
        double xx = 0, yy = 0, xy = 0, sse = 0;
        for (size_t i = start; i < end; ++i) {
            auto &r = samples[i];
            auto a = r.omega, b = signal.predict(r, shift);
            if (!paired) {
                a = V(norm(a), 0, 0);
                b = V(norm(b), 0, 0);
            }
            x += a;
            y += b;
            xx += a.dot(a);
            yy += b.dot(b);
            xy += a.dot(b);
            sse += (a - b).dot(a - b);
        }
        double n = double(end - start);
        xx = std::max(0., xx - x.dot(x) / n);
        yy = std::max(0., yy - y.dot(y) / n);
        double rho = xx * yy > 1e-25 ? (xy - x.dot(y) / n) / std::sqrt(xx * yy) : 0;
        return {std::clamp(rho, -1., 1.), std::sqrt(sse / n), std::sqrt(std::min(xx, yy) / n), end - start};
    }
    struct Peak {
        Ns shift;
        Score score;
    };
    vector<Peak> find(size_t begin, size_t end, J *curve = nullptr) const {
        vector<Peak> coarse, candidates;
        for (auto delta = low; delta <= high; delta += 1000000) {
            job.check();
            auto s = score(delta, begin, end);
            coarse.push_back({delta, s});
            if (curve)
                curve->push_back({{"delta_ms", delta * 1e-6}, {"score", s.corr}, {"rms", s.rms}});
        }
        for (size_t i = 0; i < coarse.size(); ++i) {
            auto x = coarse[i].score.corr;
            if ((!i || x > coarse[i - 1].score.corr) &&
                (i + 1 == coarse.size() || x >= coarse[i + 1].score.corr))
                candidates.push_back(coarse[i]);
        }
        auto higher = [](const Peak &a, const Peak &b) { return a.score.corr > b.score.corr; };
        std::stable_sort(candidates.begin(), candidates.end(), higher);
        if (candidates.size() > 8)
            candidates.resize(8);
        for (auto &peak : candidates) {
            job.check();
            auto center = peak.shift;
            for (auto d = std::max<Ns>(low, center - 900000); d <= std::min<Ns>(high, center + 900000);
                 d += 100000) {
                auto s = score(d, begin, end);
                if (s.corr > peak.score.corr)
                    peak = {d, s};
            }
        }
        std::stable_sort(candidates.begin(), candidates.end(), higher);
        return candidates;
    }
};
} // namespace
J searchLag(const ImuChannel &channel, const VisualMotion &motion, const J &options, Job &job) {
    job.check();
    bool paired = channel.paired;
    int lower = options.value("min_ms", -40), upper = options.value("max_ms", 40);
    require(lower >= -2000 && upper <= 2000 && upper - lower >= 4, "invalid lag range");
    Signal signal(channel);
    Search search{signal, paired, {}, job, lower * 1000000LL, upper * 1000000LL};
    auto use = [&](const MotionRate &rate) {
        if (signal.covers(addNs(rate.begin, search.low), addNs(rate.end, search.high)))
            search.samples.push_back(rate);
    };
    if (paired)
        for (auto &row : channel.rows)
            use({row.time, row.time, row.visual});
    else
        for (auto &r : motion.rates)
            use(r);
    size_t n = search.samples.size();
    require(n >= 50, "less than 50 observations with common time support");
    auto &samples = search.samples;
    auto cut = n * 4 / 5;
    size_t hold = cut;
    auto boundary = addNs(samples[cut - 1].end, search.high);
    while (hold < n && addNs(samples[hold].begin, search.low) <= boundary)
        ++hold;
    require(n - hold >= 10, "insufficient separated holdout after lag guard");
    J curve = J::array(), peaks = J::array(), windows = J::array();
    auto maxima = search.find(0, cut, &curve);
    auto top = maxima.front();
    double shift = top.shift * 1e-6;
    for (auto &peak : maxima) {
        auto s = peak.score.data();
        s["delta_ms"] = peak.shift * 1e-6;
        peaks.push_back(s);
    }
    double spread = 0;
    for (size_t k = 0; k < 3; k++) {
        auto begin = k * cut / 3, end = (k + 1) * cut / 3;
        auto best = search.find(begin, end).front();
        auto row = best.score.data();
        row.update(J{{"first_ns", samples[begin].begin},
                     {"last_ns", samples[end - 1].end},
                     {"best_ms", best.shift * 1e-6}});
        windows.push_back(row);
        spread = std::max(spread, std::abs(best.shift * 1e-6 - shift));
    }
    double width = 0;
    for (auto &row : curve)
        if (row["score"].get<double>() >= top.score.corr - .005)
            width += 1;
    bool strong = top.score.excitation >= .015;
    string reason;
    if (!strong)
        reason = "low_excitation";
    else if (top.shift <= search.low || top.shift >= search.high)
        reason = "peak_on_boundary";
    else if (top.score.corr < .5)
        reason = "poor_correlation";
    else if (maxima.size() > 1 && top.score.corr - maxima[1].score.corr < .02)
        reason = "multiple_peaks";
    else if (spread > std::max(3., (upper - lower) * .06))
        reason = "window_disagreement";
    else if (width > .65 * (upper - lower))
        reason = "broad_peak";
    bool unique = reason.empty();
    J series = J::array();
    V energy{};
    for (size_t i = 0; i < n; ++i) {
        auto &r = samples[i];
        Ns mid = addNs(r.begin, subtractNs(r.end, r.begin) / 2);
        auto v = signal.predict(r, top.shift);
        if (i < cut)
            energy += r.omega.mul(r.omega);
        series.push_back({{"time_ns", mid},
                          {"begin_ns", r.begin},
                          {"end_ns", r.end},
                          {"visual", xyz(r.omega)},
                          {"imu", xyz(v)},
                          {"split", i < cut    ? "fit"
                                    : i < hold ? "guard"
                                               : "holdout"}});
    }
    for (int k = 0; k < 3; ++k)
        energy[k] = std::sqrt(energy[k] / cut);
    J report = {{"schema_version", 2},
                {"task", "timecheck"},
                {"mode", paired ? "paired_axes" : "board_magnitude"},
                {"direction", "t_imu=t_camera+delta"},
                {"unique", unique},
                {"reason", reason},
                {"delta_ms", unique ? J(shift) : J(nullptr)},
                {"candidate_ms", shift},
                {"driver_applied_ns", options.value("driver_applied_ns", Ns(0))},
                {"fit", top.score.data()},
                {"holdout", search.score(top.shift, hold, n).data()},
                {"guard_samples", hold - cut},
                {"axis_rms", xyz(energy)},
                {"segments", signal.segment.back() + 1},
                {"support_samples", n},
                {"gyro_bias", xyz(signal.bias)},
                {"static_bias_applied", signal.stationary},
                {"sha256", channel.info.at("sha256")},
                {"curve", std::move(curve)},
                {"peaks", std::move(peaks)},
                {"near_peak_ms", width},
                {"max_window_difference_ms", spread},
                {"windows", std::move(windows)},
                {"series", std::move(series)},
                {"frames", motion.frames}};
    report["total_ns"] = unique ? J(addNs(options.value("driver_applied_ns", Ns(0)), top.shift)) : J(nullptr);
    report["downstream_ns"] = unique ? J(top.shift) : J(nullptr);
    report["secondary_ratio"] =
        maxima.size() > 1 && top.score.corr > 0 ? J(maxima[1].score.corr / top.score.corr) : J(nullptr);
    if (lower <= 0 && upper >= 0) {
        auto before = search.score(0, hold, n);
        report["holdout_zero"] = before.data();
        report["holdout_rms_change"] = report["holdout"]["rms"].get<double>() - before.rms;
    }
    return report;
}
J timeCheck(const J &config, const fs::path &base, Job &job) {
    auto data = analyzeChannels(config, base, job);
    require(data.streams.size() == 1, "one gyro stream required");
    auto &channel = data.streams.front();
    require(channel.paired != config.contains("camera"),
            "provide paired visual columns or camera observations");
    auto motion = channel.paired ? VisualMotion{} : boardRates(config.at("camera"), base, job);
    auto result = searchLag(channel, motion, config.value("lag", J::object()), job);
    result["request"] = config;
    return result;
}
void saveLag(const J &report, const fs::path &target, Job &job) {
    job.check();
    auto dest = fs::absolute(target).lexically_normal();
    require(!dest.filename().empty() && !fs::exists(dest), "new lag directory required");
    auto temp = dest;
    temp += ".tmp-" + std::to_string(cv::getTickCount());
    require(fs::create_directories(temp), "cannot stage lag result");
    try {
        std::ostringstream csv;
        csv.imbue(std::locale::classic());
        csv << std::setprecision(17) << "delta_ms,correlation,rms_rad_s\n";
        for (auto &r : report.at("curve"))
            csv << r.at("delta_ms").get<double>() << ',' << r.at("score").get<double>() << ','
                << r.at("rms").get<double>() << '\n';
        writeFile(temp / "lag.csv", csv.str());
        auto s = report.dump();
        writeFile(temp / "timecheck.json", s);
        writeFile(temp / "timecheck.sha256", digest(s));
        require(J::parse(bytes(temp / "timecheck.json")) == report, "lag readback failed");
        publishDirectory(temp, dest, job);
    } catch (...) {
        std::error_code ec;
        fs::remove_all(temp, ec);
        throw;
    }
}
} // namespace studio
