#include "TargetPose.hpp"
#include <algorithm>
namespace studio {
using namespace mono;
J BoardFit::document() const {
    auto r = pose.rot();
    auto t = pose.t();
    J matrix = J::array();
    for (int i = 0; i < 3; i++)
        matrix.push_back({r(i, 0), r(i, 1), r(i, 2), t[i]});
    matrix.push_back({0, 0, 0, 1});
    return {{"matrix", matrix}, {"unit", "m"}, {"rms_px", rms}, {"valid_points", points}};
}
vector<BoardFit> estimateBoardPose(const Camera &k, int w, int h, const View &input, Job &job) {
    job.check();
    if (input.x.size() != input.p.size() || input.x.empty())
        return {};
    // IPPE and the pose-only optimizer operate in the printed plane. Restore the board datum below.
    const double z = input.x.front()[2];
    View v;
    vector<V> rays;
    v.id = input.id;
    for (size_t i = 0; i < input.p.size(); i++) {
        auto p = input.p[i];
        auto x = input.x[i];
        if (!std::isfinite(norm(x)) || x[2] != z)
            throw std::invalid_argument("non-planar board");
        V ray;
        if (!(p.x >= 0 && p.y >= 0 && p.x < w && p.y < h) || !k.ray(p, ray))
            continue;
        rays.push_back(ray);
        v.p.push_back(p);
        v.x.push_back({x[0], x[1], 0});
    }
    if (v.p.size() < 6)
        return {};
    Request req;
    req.w = w;
    req.h = h;
    vector<BoardFit> fits;
    for (auto seed : boardCandidates(v, k)) {
        J log;
        Seed s{k, {seed}};
        if (!refine(s, {v}, 0, req, job, log))
            continue;
        auto pose = s.poses.front();
        auto rot = pose.rot();
        double sum = 0;
        for (size_t i = 0; i < v.p.size(); i++) {
            V point = rot * v.x[i] + pose.t();
            P pixel;
            if (point.dot(rays[i]) <= 0 || !k.project(point, pixel)) {
                sum = INFINITY;
                break;
            }
            auto diff = pixel - v.p[i];
            sum += diff.dot(diff);
        }
        if (!std::isfinite(sum))
            continue;
        auto t = pose.t() - rot * V(0, 0, z);
        for (int i = 0; i < 3; i++)
            pose.a[3 + i] = t[i];
        fits.push_back({pose, std::sqrt(sum / v.p.size()), v.p.size()});
    }
    std::sort(fits.begin(), fits.end(), [](auto &a, auto &b) { return a.rms < b.rms; });
    if (fits.size() == 2 && norm(fits[0].pose.rot() - fits[1].pose.rot()) < 1e-5 &&
        norm(fits[0].pose.t() - fits[1].pose.t()) < 1e-6)
        fits.pop_back();
    return fits;
}
} // namespace studio
