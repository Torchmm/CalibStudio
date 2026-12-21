#include "Rectifier.hpp"
namespace mono {
cv::Mat Map::apply(const cv::Mat &im) const {
    if (im.empty() || im.size() != mask.size())
        throw std::invalid_argument("size mismatch");
    cv::Mat out;
    cv::remap(im, out, xy, cv::noArray(), cv::INTER_LINEAR);
    out.setTo(cv::Scalar(37, 20, 35), mask == 0);
    return out;
}
Map rectifyMap(Camera k, int w, int h, double hfov, double yaw, double pitch, double circle) {
    if (!(hfov > 0 && hfov < 179 && w > 0 && h > 0))
        throw std::invalid_argument("invalid output camera");
    double f = w * .5 / tan(hfov * CV_PI / 360), cx = (w - 1) * .5, cy = (h - 1) * .5;
    J spec = {{"model", models[k.m]}, {"source", k.params()}, {"size", {w, h}}, {"virtual_K", {f, f, cx, cy}},
              {"hfov", hfov},         {"yaw", yaw},           {"pitch", pitch}, {"circle_radius", circle}};
    static thread_local Map cache;
    if (spec == cache.spec)
        return cache;
    cv::Matx33d a, b;
    cv::Rodrigues(V(0, yaw * CV_PI / 180, 0), a);
    cv::Rodrigues(V(pitch * CV_PI / 180, 0, 0), b);
    auto R = a * b;
    double limit = k.m == 1 ? k.limit() : CV_PI;
    Map out{cv::Mat(h, w, CV_32FC2, cv::Scalar(-1, -1)), cv::Mat::zeros(h, w, CV_8U), spec};
    cv::parallel_for_(cv::Range(0, h), [&](const cv::Range &rows) {
        for (int y = rows.start; y < rows.end; y++)
            for (int x = 0; x < w; x++) {
                V d = R * V((x - cx) / f, (y - cy) / f, 1), ray;
                P p;
                if (!k.project(d, p) || p.x < -1e-8 || p.y < -1e-8 || p.x > w - 1 + 1e-8 ||
                    p.y > h - 1 + 1e-8)
                    continue;
                if (circle > 0 && norm(p - P(cx, cy)) > circle)
                    continue;
                if (k.m == 1 ? atan2(hypot(d[0], d[1]), d[2]) >= limit
                             : (!k.ray(p, ray) || norm(ray - cv::normalize(d)) > 1e-5))
                    continue;
                out.xy.at<cv::Vec2f>(y, x) = {float(abs(p.x) < 1e-8 ? 0 : p.x),
                                              float(abs(p.y) < 1e-8 ? 0 : p.y)};
                out.mask.at<uchar>(y, x) = 255;
            }
    });
    return cache = out;
}
} // namespace mono
