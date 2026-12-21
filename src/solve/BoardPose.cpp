#include "Wide.hpp"
namespace mono {
vector<Pose> boardCandidates(const View &v, const Camera &k) {
    vector<Pose> candidates;
    vector<V> rays;
    V mean{};
    vector<cv::Point3d> x;
    for (size_t i = 0; i < v.p.size(); i++) {
        V r;
        if (k.ray(v.p[i], r)) {
            rays.push_back(r);
            mean += r;
            x.emplace_back(v.x[i]);
        }
    }
    if (rays.size() < 6 || norm(mean) < 1e-6)
        return {};
    auto edge = V(x[1] - x[0]);
    if (std::none_of(x.begin() + 2, x.end(),
                     [&](auto p) { return norm(edge.cross(V(p - x[0]))) > 1e-10 * edge.dot(edge); }))
        return {};
    V z = cv::normalize(mean), a = cv::normalize((abs(z[1]) < .9 ? V(0, 1, 0) : V(1, 0, 0)).cross(z)),
      b = z.cross(a);
    R Q(a[0], a[1], a[2], b[0], b[1], b[2], z[0], z[1], z[2]);
    vector<P> p;
    for (auto d : rays) {
        auto r = Q * d;
        if (r[2] <= 1e-5)
            return {};
        p.emplace_back(r[0] / r[2], r[1] / r[2]);
    }
    vector<V> rs, ts;
    try {
        cv::solvePnPGeneric(x, p, R::eye(), cv::noArray(), rs, ts, false, cv::SOLVEPNP_IPPE);
    } catch (const cv::Exception &) {
        return {};
    }
    for (size_t i = 0; i < rs.size(); i++) {
        R rot;
        cv::Rodrigues(rs[i], rot);
        rot = Q.t() * rot;
        V t = Q.t() * ts[i], axis;
        cv::Rodrigues(rot, axis);
        bool front = true;
        for (size_t j = 0; j < x.size(); j++)
            if ((rot * V(x[j]) + t).dot(rays[j]) <= 0)
                front = false;
        if (!front)
            continue;
        candidates.emplace_back(axis, t);
    }
    return candidates;
}
bool boardPose(const View &v, const Camera &k, Pose &out) {
    double best = INFINITY;
    for (const auto &pose : boardCandidates(v, k)) {
        double cost = score({k, {pose}}, {v}, 1.5);
        if (cost < best) {
            best = cost;
            out = pose;
        }
    }
    return std::isfinite(best);
}
} // namespace mono
