#include "StereoRectifier.hpp"
namespace studio {
using namespace mono;
namespace {
template <int M, int N> J arrayOf(const cv::Matx<double, M, N> &m) {
    J out = J::array();
    for (int i = 0; i < M; i++) {
        J row = J::array();
        for (int j = 0; j < N; j++)
            row.push_back(m(i, j));
        out.push_back(std::move(row));
    }
    return out;
}
} // namespace
std::optional<P> StereoMap::pixel(int side, P raw) const {
    V ray;
    if (!ready() || side < 0 || side > 1 || !camera[side].ray(raw, ray))
        return {};
    auto d = rotation[side] * ray;
    if (d[2] <= 1e-8)
        return {};
    P p(focal * d[0] / d[2] + cx, focal * d[1] / d[2] + cy);
    if (!(p.x >= 0 && p.y >= 0 && p.x < common.cols - 1 && p.y < common.rows - 1) ||
        !common.at<uchar>(cvRound(p.y), cvRound(p.x)))
        return {};
    return p;
}
cv::Mat StereoMap::remap(int side, const cv::Mat &source) const {
    rig::require(ready() && side >= 0 && side < 2 && !source.empty(), "rectification unavailable");
    cv::Mat result;
    cv::remap(source, result, map[side], cv::noArray(), cv::INTER_LINEAR);
    result.setTo(cv::Scalar(30, 20, 15), mask[side] == 0);
    return result;
}
StereoMap rectifyStereo(const Camera &a, const Camera &b, cv::Size first, cv::Size second,
                        const Pose &relative, Job &job) {
    job.check();
    StereoMap out;
    out.camera[0] = a;
    out.camera[1] = b;
    auto fail = [&](string reason) {
        StereoMap disabled;
        disabled.spec = {{"available", false}, {"reason", reason}};
        return disabled;
    };
    int w = std::min(first.width, second.width), h = std::min(first.height, second.height);
    rig::require(w >= 2 && h >= 2 && int64_t(w) * h <= 64000000, "invalid virtual image size");
    V center = rig::inverse(relative).t();
    double length = norm(center);
    if (length < 1e-8)
        return fail("zero_baseline");
    V x = center / length, za(0, 0, 1), zb = relative.rot().t() * za;
    if (norm(x.cross(za)) < .1 || norm(x.cross(zb)) < .1)
        return fail("baseline_near_optical_axis");
    V y = (za + zb).cross(x);
    if (norm(y) < 1e-6)
        return fail("opposing_optical_axes");
    y = cv::normalize(y);
    V z = x.cross(y);
    out.rotation[0] = R(x[0], x[1], x[2], y[0], y[1], y[2], z[0], z[1], z[2]);
    out.rotation[1] = out.rotation[0] * relative.rot().t();
    // Square-pixel virtual pinhole with common principal point and 90 degree horizontal field.
    double f = out.focal = .5 * w, cx = out.cx = .5 * (w - 1), cy = out.cy = .5 * (h - 1);
    for (int side = 0; side < 2; side++) {
        auto size = side ? second : first;
        auto &k = out.camera[side];
        auto back = out.rotation[side].t();
        auto &map = out.map[side], &mask = out.mask[side];
        map = cv::Mat(h, w, CV_32FC2, cv::Scalar(-1, -1));
        mask = cv::Mat::zeros(h, w, CV_8U);
        double limit = k.m == 1 ? k.limit() : CV_PI;
        cv::parallel_for_(cv::Range(0, h), [&](const cv::Range &r) {
            for (int j = r.start; j < r.end && !job.cancel; j++)
                for (int i = 0; i < w; i++) {
                    V d = back * V((i - cx) / f, (j - cy) / f, 1.), ray;
                    P p;
                    if (!k.project(d, p) || p.x < 0 || p.y < 0 || p.x >= size.width - 1 ||
                        p.y >= size.height - 1)
                        continue;
                    if (k.m == 1 ? std::atan2(std::hypot(d[0], d[1]), d[2]) >= limit
                                 : (!k.ray(p, ray) || norm(ray - cv::normalize(d)) > 1e-5))
                        continue;
                    map.at<cv::Vec2f>(j, i) = {float(p.x), float(p.y)};
                    mask.at<uchar>(j, i) = 255;
                }
        });
        job.check();
    }
    cv::bitwise_and(out.mask[0], out.mask[1], out.common);
    double overlap = double(cv::countNonZero(out.common)) / (w * h);
    if (overlap < .05)
        return fail("insufficient_common_view");
    cv::Matx34d p1(f, 0, cx, 0, 0, f, cy, 0, 0, 0, 1, 0), p2 = p1;
    p2(0, 3) = -f * length;
    out.Q = cv::Matx44d(1, 0, 0, -cx, 0, 1, 0, -cy, 0, 0, 0, f, 0, 0, 1 / length, 0);
    out.spec = {{"available", true},
                {"size", {w, h}},
                {"crop", {0, 0, w, h}},
                {"focal_px", f},
                {"common_fraction", overlap},
                {"baseline_m", length},
                {"disparity", "left_u_minus_right_u"},
                {"R1", arrayOf(out.rotation[0])},
                {"R2", arrayOf(out.rotation[1])},
                {"P1", arrayOf(p1)},
                {"P2", arrayOf(p2)},
                {"Q", arrayOf(out.Q)},
                {"Q_frame", "rectified_left_m"}};
    return out;
}
} // namespace studio
