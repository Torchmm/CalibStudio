#include "ViState.hpp"
namespace studio::vi {
namespace {
Quatd orientation(const Frame &f, const Installation &s) {
    return f.wc * s.ic.conjugate();
}
size_t bracket(const Frames &v, Ns t) {
    auto next =
        std::upper_bound(v.begin(), v.end(), t, [](Ns stamp, const Frame &f) { return stamp < f.time; });
    return std::clamp<size_t>(next - v.begin(), 1, v.size() - 1);
}
Quatd rotationAt(const Frames &v, Ns t, const Installation &s) {
    auto i = bracket(v, t);
    auto &a = v[i - 1], &b = v[i];
    return orientation(a, s).slerp(secondsSince(t, a.time) / secondsSince(b.time, a.time), orientation(b, s));
}
} // namespace
void interpolate(Spline &curve, const Installation &s, const Frames &v) {
    for (int j = 0; j < curve.grid.controls; ++j) {
        Ns t = addNs(curve.grid.start, (j - 1) * curve.grid.step - std::llround(s.shift * 1.e9));
        auto i = bracket(v, t);
        auto &a = v[i - 1], &b = v[i];
        double u = secondsSince(t, a.time) / secondsSince(b.time, a.time);
        auto r = rotationAt(v, t, s);
        curve.q[j] = r;
        curve.p[j] = (1 - u) * a.position + u * b.position - r * s.lever;
    }
}
// Integrate the force equation against triangular windows. This is the weak form
// of p_C'' = R(a_m-b_a) + g + R'' t_IC, with R'' = R([alpha]x+[omega]x^2).
mono::J initialize(Installation &s, const Frames &v, const ImuChannel &imu, double mag) {
    Ns shift = std::llround(s.shift * 1.e9);
    struct Equation {
        Mat lever, rot;
        Vec3 rhs;
    };
    std::vector<Equation> eq;
    for (size_t i = 3; i + 3 < v.size(); i++) {
        auto &a = v[i - 3], &b = v[i], &c = v[i + 3];
        double l = secondsSince(b.time, a.time), r = secondsSince(c.time, b.time), scale = 2. / (l + r);
        if (l > .32 || r > .32)
            continue;
        Vec3 ddp = scale * ((c.position - b.position) / r - (b.position - a.position) / l);
        Mat ra = orientation(a, s).toRotationMatrix(), rb = orientation(b, s).toRotationMatrix(),
            rc = orientation(c, s).toRotationMatrix();
        Mat ddr = scale * ((rc - rb) / r - (rb - ra) / l);
        auto it = std::lower_bound(imu.rows.begin(), imu.rows.end(), addNs(a.time, shift),
                                   [](const auto &sample, Ns t) { return sample.time < t; });
        double sum = 0;
        Mat rot = Mat::Zero();
        Vec3 force = Vec3::Zero();
        for (; it != imu.rows.end() && it->time < addNs(c.time, shift); ++it) {
            Ns t = subtractNs(it->time, shift);
            double w = t <= b.time ? secondsSince(t, a.time) / l : secondsSince(c.time, t) / r;
            Mat m = rotationAt(v, t, s).toRotationMatrix();
            sum += w;
            rot += w * m;
            force += w * (m * vector3(it->accel));
        }
        if (sum >= 3)
            eq.push_back({ddr, rot / sum, ddp - force / sum});
    }
    if (eq.size() < 12)
        throw std::invalid_argument("insufficient acceleration windows");
    auto fit = [&](bool fixed) {
        int n = fixed ? 6 : 9;
        cv::Mat design(int(3 * eq.size()), n, CV_64F), rhs(design.rows, 1, CV_64F), sol;
        double ratio = 0;
        for (int pass = 0; pass < 4; pass++) {
            int j = 0;
            for (auto &e : eq) {
                double d = (e.rhs - e.lever * s.lever + e.rot * s.ba - s.gravity).norm();
                double w = pass == 0 ? 1. : std::sqrt(.4 / std::max(.4, d));
                for (int a = 0; a < 3; a++, j++) {
                    rhs.at<double>(j) = w * (e.rhs[a] - (fixed ? s.gravity[a] : 0.));
                    for (int b = 0; b < 3; b++) {
                        design.at<double>(j, b) = w * e.lever(a, b);
                        design.at<double>(j, b + 3) = -w * e.rot(a, b);
                        if (!fixed)
                            design.at<double>(j, b + 6) = a == b ? w : 0.;
                    }
                }
            }
            cv::Mat singular;
            cv::SVD::compute(design, singular);
            ratio = singular.at<double>(n - 1) / singular.at<double>(0);
            if (!(ratio > 1.e-5) || !cv::solve(design, rhs, sol, cv::DECOMP_SVD))
                throw std::invalid_argument(
                    "weak lever or gravity direction, repeat with translation and tilt");
            for (int k = 0; k < 3; k++) {
                s.lever[k] = sol.at<double>(k);
                s.ba[k] = sol.at<double>(k + 3);
                if (!fixed)
                    s.gravity[k] = sol.at<double>(k + 6);
            }
        }
        return ratio;
    };
    auto ratio = fit(false);
    if (std::abs(s.gravity.norm() - mag) > 3.)
        throw std::invalid_argument("gravity initialization inconsistent");
    s.gravity.normalize();
    s.gravity *= mag;
    auto reduced = fit(true);
    return {{"windows", eq.size()},    {"singular_ratio", ratio},        {"fixed_gravity_ratio", reduced},
            {"lever_m", xyz(s.lever)}, {"gravity_m_s2", xyz(s.gravity)}, {"accelerometer_bias", xyz(s.ba)}};
}
} // namespace studio::vi
