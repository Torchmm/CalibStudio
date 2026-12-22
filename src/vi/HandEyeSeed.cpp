#include "HandEyeSeed.hpp"
#include "time/Diagnostics.hpp"
#include "io/PublishDirectory.hpp"
#include "core/CalibrationService.hpp"
#include <Eigen/Geometry>
#include <Eigen/SVD>
#include <Eigen/Eigenvalues>

namespace studio::vi {
using namespace mono;
namespace {
using Vec = Eigen::Vector3d;
using Mat = Eigen::Matrix3d;
using Q = Eigen::Quaterniond;
Vec vec(const J &j) {
    return Vec(j.at(0).get<double>(), j.at(1).get<double>(), j.at(2).get<double>());
}
J array(const Vec &v) {
    return {v.x(), v.y(), v.z()};
}
Q rotation(const Vec &v) {
    double angle = v.norm();
    return angle < 1.e-14 ? Q::Identity() : Q(Eigen::AngleAxisd(angle, v / angle));
}
struct Sample {
    Ns a, b;
    Vec visual;
};
struct Integrator {
    const vector<ImuRow> &rows;
    Vec bias;
    Vec value(size_t i) const {
        auto v = rows[i].gyro;
        return Vec(v[0], v[1], v[2]) - bias;
    }
    Vec rate(const Sample &v, Ns shift) const {
        auto a = addNs(v.a, shift), b = addNs(v.b, shift);
        if (b <= a || a < rows.front().time || b > rows.back().time)
            throw std::invalid_argument("invalid rotation interval");
        size_t i =
            std::upper_bound(rows.begin(), rows.end(), a, [](Ns t, const auto &r) { return t < r.time; }) -
            rows.begin() - 1;
        Q delta = Q::Identity();
        Ns t = a;
        while (t < b) {
            auto end = std::min(b, rows[i + 1].time);
            double u = (.5 * secondsSince(end, t) + secondsSince(t, rows[i].time)) /
                       secondsSince(rows[i + 1].time, rows[i].time);
            Vec mid = (1. - u) * value(i) + u * value(i + 1);
            delta = delta * rotation(mid * secondsSince(end, t));
            t = end;
            ++i;
        }
        Eigen::AngleAxisd aa(delta.normalized());
        return aa.axis() * (aa.angle() / secondsSince(b, a));
    }
};
struct Estimate {
    Mat r;
    Vec bias;
    double robust = 0;
    Ns shift;
};
// Log(A) = R_I_C Log(B). Centering both sets profiles a constant residual rate offset.
// The proper orthogonal Procrustes solve provides an initial rotation for SO(3) refinement.
Estimate estimate(const vector<Sample> &fit, const Integrator &imu, Ns shift) {
    vector<Vec> a;
    for (const auto &v : fit)
        a.push_back(imu.rate(v, shift));
    Mat r = Mat::Identity();
    Vec bias = Vec::Zero();
    double cutoff = .06, cost = 0;
    for (int pass = 0; pass < 6; pass++) {
        double sum = 0;
        Vec x = Vec::Zero(), y = x;
        Mat cross = Mat::Zero();
        for (size_t i = 0; i < fit.size(); i++) {
            auto &b = fit[i].visual;
            double diff = (a[i] - r * b - bias).norm();
            double w = pass == 0 ? 1. : cutoff / std::max(cutoff, diff);
            x += w * a[i];
            y += w * b;
            sum += w;
            cross += w * a[i] * b.transpose();
        }
        cross -= x * y.transpose() / sum;
        Eigen::JacobiSVD<Mat> svd(cross, Eigen::ComputeFullU | Eigen::ComputeFullV);
        Mat d = Mat::Identity();
        d(2, 2) = (svd.matrixU() * svd.matrixV().transpose()).determinant() < 0 ? -1 : 1;
        r = svd.matrixU() * d * svd.matrixV().transpose();
        bias = (x - r * y) / sum;
    }
    // Geodesic hand-eye residual Log(A R B^-1 R^-1) in the IMU frame.
    for (size_t i = 0; i < fit.size(); i++) {
        double dt = secondsSince(fit[i].b, fit[i].a);
        Q err = rotation((a[i] - bias) * dt) * rotation(-dt * r * fit[i].visual);
        double angle = Eigen::AngleAxisd(err).angle() / dt;
        cost += angle <= cutoff ? .5 * angle * angle : cutoff * (angle - .5 * cutoff);
    }
    return {r, bias, cost / fit.size(), shift};
}
J residuals(const vector<Sample> &samples, const Integrator &imu, const Estimate &e) {
    double ss = 0;
    Vec sum = Vec::Zero();
    vector<double> error;
    for (auto &s : samples) {
        Vec d = imu.rate(s, e.shift) - e.bias - e.r * s.visual;
        ss += d.squaredNorm();
        sum += d.cwiseProduct(d);
        error.push_back(d.norm());
    }
    std::sort(error.begin(), error.end());
    return {{"samples", samples.size()},
            {"rms_rad_s", std::sqrt(ss / samples.size())},
            {"axis_rms_rad_s", array((sum / samples.size()).cwiseSqrt())},
            {"median_rad_s", error[error.size() / 2]},
            {"p95_rad_s", error[(error.size() * 95 - 1) / 100]}};
}
} // namespace
J align(const J &lag, const ImuChannel &channel, Job &job) {
    if (lag.at("mode") != "board_magnitude" || channel.paired || !channel.acceleration ||
        lag.at("sha256") != channel.info.at("sha256"))
        throw std::invalid_argument("synchronized six-axis and visual sources required");
    J out = {{"schema_version", 2}, {"task", "vi_seed"},     {"usable", false},
             {"R_I_C", nullptr},    {"delta_ms", nullptr},   {"direction", "t_imu=t_camera+delta"},
             {"reason", ""},        {"warnings", J::array()}};
    auto reject = [&](string why) {
        out["reason"] = why;
        return out;
    };
    if (channel.info.at("counts").at("saturation").get<size_t>() > 0)
        return reject("saturation");
    if (channel.gyroLimit <= 0)
        out["warnings"].push_back("gyro_range_unknown");
    if (!lag.at("unique").get<bool>())
        return reject(lag.at("reason"));
    vector<Sample> fit, hold;
    Vec mean = Vec::Zero();
    Mat cov = Mat::Zero();
    for (auto &s : lag.at("series")) {
        Sample v{s.at("begin_ns"), s.at("end_ns"), vec(s.at("visual"))};
        if (s.at("split") == "holdout")
            hold.push_back(v);
        if (s.at("split") != "fit")
            continue;
        fit.push_back(v);
        mean += v.visual;
        cov += v.visual * v.visual.transpose();
    }
    if (fit.size() < 30 || hold.size() < 10)
        return reject("insufficient_intervals");
    mean /= fit.size();
    cov = cov / fit.size() - mean * mean.transpose();
    Eigen::SelfAdjointEigenSolver<Mat> solver(cov);
    Vec eig = solver.eigenvalues();
    out["angular_variances"] = array(eig);
    if (eig[1] < std::max(.0025, .015 * eig[2]))
        return reject("single_axis");
    int reverse = 0;
    for (int j = 0; j < 3; ++j) {
        int pos = 0, neg = 0;
        for (auto &v : fit) {
            auto d = v.visual.dot(solver.eigenvectors().col(j));
            pos += d > .1;
            neg += d < -.1;
        }
        out["direction_counts"].push_back({pos, neg});
        reverse += std::min(pos, neg) >= 5;
    }
    if (reverse < 2)
        out["warnings"].push_back("repeat_bidirectional_rotations");
    Integrator imu{channel.rows, vec(lag.at("gyro_bias"))};
    auto ns = [](double ms) { return Ns(std::llround(ms * 1.e6)); };
    Ns low = ns(lag.at("curve").front().at("delta_ms")), high = ns(lag.at("curve").back().at("delta_ms"));
    auto start = ns(lag.at("candidate_ms"));
    auto best = estimate(fit, imu, start);
    for (Ns step : {500000, 50000}) {
        auto origin = best.shift;
        for (int i = -12; i <= 12; ++i) {
            job.check();
            auto t = origin + i * step;
            if (t < low || t > high)
                continue;
            auto current = estimate(fit, imu, t);
            if (current.robust < best.robust)
                best = current;
        }
    }
    out["fit"] = residuals(fit, imu, best);
    out["holdout"] = residuals(hold, imu, best);
    out["initial_ms"] = start * 1.e-6;
    out["gyro_bias_rad_s"] = array(imu.bias + best.bias);
    if (best.shift <= low || best.shift >= high || std::abs(best.shift - start) >= 6400000)
        return reject("refinement_boundary");
    if (out["fit"]["median_rad_s"].get<double>() > .15 || out["fit"]["p95_rad_s"].get<double>() > .5 ||
        best.bias.norm() > .25)
        return reject("motion_inconsistent_check_fixed_board");
    if (out["holdout"]["median_rad_s"].get<double>() > .15)
        out["warnings"].push_back("holdout_inconsistent");
    out["usable"] = true;
    out["delta_ms"] = best.shift * 1.e-6;
    out["R_I_C"] = J::array();
    for (int i = 0; i < 3; ++i)
        out["R_I_C"].push_back(array(best.r.row(i).transpose()));
    return out;
}
J seed(const J &request, const fs::path &base, Job &job) {
    if (!request.contains("camera") || !request.at("camera").at("fixed_board").get<bool>())
        throw std::invalid_argument("固定标定板并移动刚性模组后重新采集");
    auto channels = analyzeChannels(request, base, job);
    if (channels.streams.size() != 1 || channels.streams[0].paired || !channels.streams[0].acceleration)
        throw std::invalid_argument("six-axis stream plus original images required");
    auto &imu = channels.streams.front();
    auto motion = boardRates(request.at("camera"), base, job);
    auto lag = searchLag(imu, motion, request.value("lag", J::object()), job);
    auto out = align(lag, imu, job);
    if (request.at("camera").value("shutter", "unknown") != "global")
        out["warnings"].push_back("shutter_not_verified_global");
    out["request"] = request;
    out["timing"] = std::move(lag);
    return out;
}
void saveSeed(const J &result, const fs::path &dest, Job &job) {
    job.check();
    if (dest.filename().empty() || fs::exists(dest))
        throw std::invalid_argument("new VI seed directory required");
    auto tmp = dest;
    tmp += ".tmp-" + std::to_string(cv::getTickCount());
    if (!fs::create_directories(tmp))
        throw std::runtime_error("cannot stage VI seed");
    try {
        auto s = result.dump();
        writeFile(tmp / "seed.json", s);
        writeFile(tmp / "seed.sha256", digest(s));
        if (J::parse(bytes(tmp / "seed.json")) != result)
            throw std::runtime_error("VI readback failed");
        publishDirectory(tmp, dest, job);
    } catch (...) {
        std::error_code ec;
        fs::remove_all(tmp, ec);
        throw;
    }
}
} // namespace studio::vi
