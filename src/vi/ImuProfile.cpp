#include "Allan.hpp"
#include "core/CalibrationService.hpp"
#include "io/PublishDirectory.hpp"
#include <cmath>
namespace studio {
using namespace mono;
namespace {
const std::array<string, 6> names = {"gx", "gy", "gz", "ax", "ay", "az"};
void require(bool ok, const string &reason) {
    if (!ok)
        throw std::invalid_argument(reason);
}
J base(string source, double dt, const J &options) {
    require(std::isfinite(dt) && dt > 0, "invalid sample period");
    if (options.contains("bandwidth_hz") && !options.at("bandwidth_hz").is_null())
        require(options.at("bandwidth_hz").is_number() && options.at("bandwidth_hz").get<double>() > 0,
                "invalid bandwidth");
    return {{"schema_version", 2},
            {"task", "allan"},
            {"source", source},
            {"dt_s", dt},
            {"bandwidth_hz", options.value("bandwidth_hz", J(nullptr))},
            {"filter", options.value("filter", "unknown")},
            {"intrinsic_correction", "as supplied, SI conversion only, no gain or cross-axis correction"},
            {"sampling_assumption", "uncorrelated samples, no bandwidth correction"},
            {"axis_order", names},
            {"axes", J::object()}};
}
void append(J &result, size_t i, J axis) {
    double dt = result.at("dt_s");
    string unit = i < 3 ? "rad/s" : "m/s^2";
    axis["unit"] = unit;
    axis["N_unit"] = unit + "/sqrt(Hz)";
    axis["K_unit"] = unit + "/s/sqrt(Hz)";
    for (auto key : {"N", "K"}) {
        bool white = string(key) == "N";
        auto &target = axis[white ? "sample_sigma" : "bias_increment_sigma"];
        target = nullptr;
        auto &fit = axis.at(key);
        if (fit.is_null())
            continue;
        double x = fit.at("value").get<double>() * (white ? 1 / std::sqrt(dt) : std::sqrt(dt));
        require(std::isfinite(x) && x > 0, "invalid noise coefficient");
        target = x;
    }
    result["axes"][names[i]] = std::move(axis);
}
} // namespace
J importNoise(const J &profile) {
    string source = profile.at("source");
    require(source == "manufacturer" || source == "user", "expected manufacturer or user noise source");
    require(profile.at("units") == "SI" && profile.at("axis_order") == J(names),
            "expected SI coefficients and explicit axis order");
    auto result = base(source, profile.at("dt_s"), profile);
    for (auto key : {"K", "N"})
        require(profile.at(key).is_array() && profile.at(key).size() == 6, "six noise coefficients required");
    for (int i = 0; i < 6; i++) {
        J axis;
        for (auto key : {"K", "N"}) {
            auto &v = profile.at(key)[i];
            require(v.is_number() && v.get<double>() > 0, "positive noise coefficient required");
            axis[key] = {{"value", v}};
        }
        append(result, i, std::move(axis));
    }
    result["profile"] = profile;
    result["provenance"] = profile.value("provenance", "");
    return result;
}
J noiseReport(const ImuChannel &input, const J &options, Job &job) {
    job.check();
    require(input.acceleration && !input.paired, "six-axis unpaired IMU required");
    const auto &rows = input.rows;
    size_t first = options.value("begin", size_t(0)), last = options.value("end", rows.size());
    require(first < last && last <= rows.size() && last - first >= 4096,
            "need at least 4096 consecutive samples");
    size_t n = last - first;
    double duration = secondsSince(rows[last - 1].time, rows[first].time), dt = duration / (n - 1);
    require(duration >= 60, "need at least 60 s of static data");
    V meanG{}, meanA{}, sqG{}, sqA{};
    double minT = 1e300, maxT = -1e300, jitter = 0;
    size_t temps = 0;
    auto stats = [](V v, V &mean, V &squares, double count) {
        auto delta = v - mean;
        mean += delta / count;
        squares += delta.mul(v - mean);
    };
    for (size_t i = first; i < last; ++i) {
        const auto &r = rows[i];
        if (i > first)
            jitter = std::max(jitter, std::abs(secondsSince(r.time, rows[i - 1].time) / dt - 1));
        require(jitter <= .02, "nonuniform time or discontinuity at line " + std::to_string(r.line));
        auto exceeds = [](V v, double limit) { return limit > 0 && cv::norm(v, cv::NORM_INF) >= limit; };
        require(!exceeds(r.gyro, input.gyroLimit) && !exceeds(r.accel, input.accelLimit),
                "saturated static samples");
        stats(r.gyro, meanG, sqG, i - first + 1);
        stats(r.accel, meanA, sqA, i - first + 1);
        if (r.temperature) {
            ++temps;
            minT = std::min(minT, *r.temperature);
            maxT = std::max(maxT, *r.temperature);
        }
    }
    double gravity = cv::norm(meanA);
    require(std::abs(gravity - 9.80665) < 1.2 && cv::norm(meanG) < .15,
            "check units, static pose or axis scale");
    require(temps == 0 || temps == n, "incomplete temperature coverage");
    require(!temps || maxT - minT <= 1., "temperature drift exceeds 1 degree, select a stable window");
    double sg = std::sqrt(cv::sum(sqG)[0] / (n - 1)), sa = std::sqrt(cv::sum(sqA)[0] / (n - 1));
    require(sg <= .10 && sa <= .6, "nonstationary signal or excessive noise");
    double dg = 0, da = 0;
    size_t blocks = std::max<size_t>(6, size_t(duration / 10));
    blocks = std::min(blocks, n / 32);
    for (size_t b = 0; b < blocks; ++b) {
        V g{}, a{};
        auto start = first + b * n / blocks, end = first + (b + 1) * n / blocks;
        for (auto j = start; j < end; ++j) {
            auto &r = rows[j];
            require(cv::norm(r.gyro - meanG) < .35 && cv::norm(r.accel - meanA) < 2,
                    "motion spike in static data");
            g += r.gyro;
            a += r.accel;
        }
        dg = std::max(dg, cv::norm(g / double(end - start) - meanG));
        da = std::max(da, cv::norm(a / double(end - start) - meanA));
    }
    require(dg < .02 && da < .25, "block means indicate motion or drift");
    auto result = base("static_fit", dt, input.info.value("spec", J::object()));
    result["window"] = {{"begin", first},
                        {"end", last},
                        {"first_ns", rows[first].time},
                        {"last_ns", rows[last - 1].time},
                        {"max_relative_jitter", jitter},
                        {"duration_s", duration},
                        {"samples", n}};
    result["channel"] = input.info.at("id");
    result["sha256"] = input.info.at("sha256");
    for (auto key : {"mapping", "gyro_scale", "accel_scale", "time_unit"})
        result["input"][key] = input.info.value(key, J(nullptr));
    auto components = [](V v) { return J::array({v[0], v[1], v[2]}); };
    result["static"] = {
        {"gyro_mean", components(meanG)},
        {"accel_mean", components(meanA)},
        {"accel_norm", gravity},
        {"up_in_sensor", components(meanA / gravity)},
        {"scale_warning", std::abs(gravity - 9.80665) > .3},
        {"axis_status", "gravity direction only, yaw and handedness require external reference"},
        {"gyro_deviation", sg},
        {"accel_deviation", sa},
        {"max_block_gyro_change", dg},
        {"max_block_accel_change", da},
        {"temperature_range", temps ? J::array({minT, maxT}) : J(nullptr)}};
    result["confidence_limits"] = "At least 16 disjoint pairs per tau. Coefficient ranges are observed "
                                  "spread, not independent confidence intervals. Single static window.";
    size_t missing = 0;
    vector<double> values(n);
    for (size_t axis = 0; axis < 6; ++axis) {
        job.check("Allan " + names[axis]);
        for (size_t j = 0; j < n; ++j) {
            auto &r = rows[first + j];
            values[j] = axis < 3 ? r.gyro[int(axis)] : r.accel[int(axis) - 3];
        }
        auto fit = allanAxis(values, dt, job);
        for (auto key : {"N", "K"})
            if (fit.at(key).is_null())
                ++missing;
        append(result, axis, std::move(fit));
    }
    result["missing_coefficients"] = missing;
    result["status"] = missing ? "partial" : "fitted";
    return result;
}
void saveNoise(const J &result, const fs::path &dest, Job &job) {
    job.check();
    if (dest.filename().empty() || fs::exists(dest))
        throw std::invalid_argument("new noise directory required");
    auto temp = dest;
    temp += ".tmp-" + std::to_string(cv::getTickCount());
    if (!fs::create_directories(temp))
        throw std::runtime_error("cannot stage noise result");
    try {
        writeFile(temp / "noise.json", result.dump(2));
        require(J::parse(bytes(temp / "noise.json")) == result, "noise readback mismatch");
        publishDirectory(temp, dest, job);
    } catch (...) {
        std::error_code ec;
        fs::remove_all(temp, ec);
        throw;
    }
}
} // namespace studio
