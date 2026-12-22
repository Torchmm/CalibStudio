#include "Projection.hpp"
namespace studio::lc {
Projection project(const Camera &k, cv::Size size, const vector<V> &points, Job &job, const cv::Mat &mask) {
    if (size.width <= 0 || size.height <= 0 || size_t(size.width) * size.height > 100000000 ||
        (!mask.empty() && (mask.size() != size || mask.type() != CV_8U)))
        throw std::invalid_argument("invalid raster or mask");
    // Store range along the ray. Z is not monotone over a super-wide field of view.
    cv::Mat1i winner(size, -1);
    Projection out;
    size_t invalid = 0, outside = 0, masked = 0;
    double limit = k.m == 1 ? k.limit() : 0;
    vector<Hit> front;
    for (size_t i = 0; i < points.size(); i++) {
        if (i % 8192 == 0)
            job.check();
        V p = points[i], ray;
        P u;
        double depth = norm(p);
        if (!std::isfinite(depth) || !k.project(p, u) ||
            (k.m == 1 && atan2(hypot(p[0], p[1]), p[2]) > limit)) {
            invalid++;
            continue;
        }
        if (u.x < 0 || u.y < 0 || u.x >= size.width || u.y >= size.height) {
            outside++;
            continue;
        }
        if (k.m != 1 && (!k.ray(u, ray) || norm(cv::normalize(ray) - p / depth) > 1e-6)) {
            invalid++;
            continue;
        }
        cv::Point pos(int(u.x), int(u.y));
        if (!mask.empty() && !mask.at<uchar>(pos)) {
            masked++;
            continue;
        }
        auto &idx = winner(pos);
        if (idx < 0) {
            idx = int(front.size());
            front.push_back({i, u, depth});
        } else if (depth < front[idx].depth)
            front[idx] = {i, u, depth};
    }
    out.stats = {
        {"input", points.size()},    {"visible", front.size()},
        {"invalid_domain", invalid}, {"out_of_bounds", outside},
        {"masked", masked},          {"occluded", points.size() - front.size() - masked - outside - invalid}};
    out.visible = std::move(front);
    return out;
}
} // namespace studio::lc
