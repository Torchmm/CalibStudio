#include "Diagnostics.hpp"
#include "core/CalibrationService.hpp"
#include "io/PublishDirectory.hpp"
#include <cmath>
#include <iomanip>
#include <numeric>
namespace studio {
using namespace mono;
namespace {
enum Flag : unsigned {
    Duplicate = 1,
    Reverse = 2,
    Gap = 4,
    Stop = 8,
    Restart = 16,
    Batch = 32,
    Clip = 64,
    HostReverse = 128
};
const std::array<string, 8> names = {"duplicate", "out_of_order", "gap",        "stop",
                                     "restart",   "host_batch",   "saturation", "host_reverse"};
using Span = std::pair<Ns, Ns>;
vector<Span> support(const ImuChannel &c) {
    vector<Span> result;
    for (auto &r : c.rows) {
        if (r.flags & (Duplicate | Reverse))
            continue;
        if (result.empty() || r.flags & (Gap | Stop | Restart))
            result.emplace_back(r.time, r.time);
        else
            result.back().second = r.time;
    }
    return result;
}
J overlap(const ImuChannel &a, const ImuChannel &b) {
    J o = {{"a", a.info.at("id")}, {"b", b.info.at("id")}, {"duration_ns", nullptr}};
    if (a.info.at("clock") == "" || a.info.at("clock") != b.info.at("clock"))
        o["reason"] = "unmapped_clocks";
    else if (a.rows.back().segment || b.rows.back().segment)
        o["reason"] = "ambiguous_segments";
    else {
        auto x = support(a), y = support(b);
        Ns sum = 0;
        size_t i = 0, j = 0;
        while (i < x.size() && j < y.size()) {
            auto start = std::max(x[i].first, y[j].first), end = std::min(x[i].second, y[j].second);
            if (start < end)
                sum = addNs(sum, subtractNs(end, start));
            if (x[i].second < y[j].second)
                ++i;
            else
                ++j;
        }
        o["duration_ns"] = sum;
    }
    return o;
}
} // namespace
string eventNames(unsigned flags) {
    string s;
    for (size_t j = 0; j < names.size(); ++j)
        if (flags & (1u << j)) {
            if (!s.empty())
                s += "|";
            s += names[j];
        }
    return s;
}
void diagnose(ImuChannel &c, Job &job) {
    auto &rows = c.rows;
    auto &info = c.info;
    if (rows.empty())
        throw std::invalid_argument("no samples");
    vector<Ns> intervals;
    for (size_t i = 1; i < rows.size(); ++i)
        if (rows[i].time > rows[i - 1].time)
            intervals.push_back(subtractNs(rows[i].time, rows[i - 1].time));
    std::sort(intervals.begin(), intervals.end());
    const Ns dt = intervals.empty() ? 0 : intervals[(intervals.size() - 1) / 2];
    const double hz = dt ? 1e9 / dt : 0;
    if (dt && ((c.expectedHz && (hz > c.expectedHz * 100 || hz < c.expectedHz / 100)) ||
               (!c.expectedHz && (hz > 1e6 || hz < .01))))
        throw std::invalid_argument(info.at("id").get<string>() + ": implausible rate " + std::to_string(hz) +
                                    " Hz, check timestamp unit and expected_hz");
    info["samples"] = rows.size();
    info["first_ns"] = rows.front().time;
    info["last_ns"] = rows.back().time;
    info["rate_hz"] = dt ? J(hz) : J(nullptr);
    info["median_ns"] = dt ? J(dt) : J(nullptr);
    info["p95_ns"] = dt ? J(intervals[(intervals.size() * 95 - 1) / 100]) : J(nullptr);
    info["max_ns"] = dt ? J(intervals.back()) : J(nullptr);
    info["interval_basis"] = "positive consecutive deltas in source order, nearest rank";
    info["loss_basis"] = "gap > 1.5 median, rounded intervals minus one, stop >= 20 medians excluded";
    info["restart_basis"] = "backward jump >= 8 median intervals or unknown rate";
    std::array<size_t, 8> counts{};
    size_t segment = 0;
    Ns high = rows.front().time, lost = 0;
    auto saturated = [](const V &v, double limit) {
        return limit > 0 && std::max({std::abs(v[0]), std::abs(v[1]), std::abs(v[2])}) >= limit;
    };
    for (size_t i = 0; i < rows.size(); ++i) {
        if (i % 2048 == 0)
            job.check();
        auto &r = rows[i];
        unsigned f = 0;
        if (i) {
            auto &prev = rows[i - 1];
            if (r.host && prev.host) {
                if (*r.host == *prev.host)
                    f |= Batch;
                if (*r.host < *prev.host)
                    f |= HostReverse;
            }
            if (r.time == high || r.time == prev.time)
                f |= Duplicate;
            else if (r.time < high) {
                if (!dt || double(subtractNs(high, r.time)) / dt >= 8) {
                    f |= Restart;
                    ++segment;
                    high = r.time;
                } else
                    f |= Reverse;
            } else {
                double ratio = dt ? double(subtractNs(r.time, high)) / dt : 0;
                if (ratio >= 20)
                    f |= Stop;
                else if (ratio > 1.5) {
                    f |= Gap;
                    lost = addNs(lost, std::llround(ratio) - 1);
                }
                high = r.time;
            }
        }
        if (saturated(r.gyro, c.gyroLimit) || saturated(r.accel, c.accelLimit))
            f |= Clip;
        r.flags = f;
        r.segment = segment;
        for (size_t j = 0; j < names.size(); ++j)
            if (f & (1u << j))
                ++counts[j];
    }
    Ns duration = 0;
    for (auto span : support(c))
        duration = addNs(duration, subtractNs(span.second, span.first));
    info["valid_ns"] = duration;
    info["segments"] = segment + 1;
    info["estimated_missing"] = dt ? J(lost) : J(nullptr);
    info["missing_fraction"] = dt ? J(double(lost) / (double(rows.size()) + lost)) : J(nullptr);
    info["saturation_fraction"] =
        c.gyroLimit || c.accelLimit ? J(double(counts[6]) / rows.size()) : J(nullptr);
    for (size_t j = 0; j < names.size(); ++j)
        info["counts"][names[j]] = counts[j];
}
Channels analyzeChannels(const J &config, const fs::path &base, Job &job) {
    auto &list = config.at("channels");
    if (!list.is_array() || list.empty())
        throw std::invalid_argument("channels required");
    Channels data;
    data.report = {{"schema_version", 2}, {"task", "channels"}, {"overlap", J::array()}};
    std::set<string> ids;
    for (const auto &spec : list) {
        if (!ids.insert(spec.at("id").get<string>()).second)
            throw std::invalid_argument("duplicate channel id");
        auto c = readCsv(spec, base, job);
        diagnose(c, job);
        for (auto &other : data.streams)
            data.report["overlap"].push_back(overlap(other, c));
        c.info["rows"] = std::to_string(data.streams.size()) + ".csv";
        data.report["channels"].push_back(c.info);
        data.streams.push_back(std::move(c));
    }
    return data;
}
void saveChannels(const Channels &data, const fs::path &target, Job &job) {
    auto dest = fs::absolute(target).lexically_normal();
    if (dest.filename().empty() || fs::exists(dest))
        throw std::invalid_argument("new output directory required");
    auto tmp = dest;
    tmp += ".tmp-" + std::to_string(cv::getTickCount());
    if (!fs::create_directories(tmp))
        throw std::runtime_error("cannot stage CSV diagnostics");
    try {
        for (size_t i = 0; i < data.streams.size(); ++i) {
            auto &c = data.streams[i];
            std::ofstream out;
            out.exceptions(std::ios::failbit | std::ios::badbit);
            out.open(tmp / (std::to_string(i) + ".csv"), std::ios::binary);
            out.imbue(std::locale::classic());
            out << std::setprecision(17) << "line,segment,stamp_ns,host_ns,gx,gy,gz";
            if (c.acceleration)
                out << ",ax,ay,az";
            if (c.paired)
                out << ",vx,vy,vz";
            out << ",temperature,status,events\n";
            for (auto &r : c.rows) {
                if (r.line % 2048 == 0)
                    job.check();
                out << r.line << ',' << r.segment << ',' << r.time << ',';
                if (r.host)
                    out << *r.host;
                auto axes = [&](const V &v) { out << ',' << v[0] << ',' << v[1] << ',' << v[2]; };
                axes(r.gyro);
                if (c.acceleration)
                    axes(r.accel);
                if (c.paired)
                    axes(r.visual);
                out << ',';
                if (r.temperature)
                    out << *r.temperature;
                out << ',' << std::quoted(r.status, '"', '"') << ',' << eventNames(r.flags) << '\n';
            }
            out.close();
        }
        J request;
        for (auto &c : data.streams) {
            auto spec = c.info.at("spec");
            spec["path"] = c.source.lexically_proximate(dest).generic_u8string();
            spec["sha256"] = c.info.at("sha256");
            request["channels"].push_back(spec);
        }
        writeFile(tmp / "request.json", request.dump(2));
        writeFile(tmp / "diagnostics.json", data.report.dump(2));
        if (J::parse(bytes(tmp / "diagnostics.json")) != data.report)
            throw std::runtime_error("diagnostics readback mismatch");
        publishDirectory(tmp, dest, job);
    } catch (...) {
        std::error_code ec;
        fs::remove_all(tmp, ec);
        throw;
    }
}
} // namespace studio
