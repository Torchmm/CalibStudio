#include "RigGeometry.hpp"
namespace studio::rig {
void require(bool ok, const string &message) {
    if (!ok)
        throw std::invalid_argument(message);
}
V logRotation(const R &rotation) {
    V axis;
    cv::Rodrigues(rotation, axis);
    return axis;
}
Pose compose(const Pose &a, const Pose &b) {
    return {logRotation(a.rot() * b.rot()), a.rot() * b.t() + a.t()};
}
Pose inverse(const Pose &a) {
    R r = a.rot().t();
    return {logRotation(r), -(r * a.t())};
}
J matrix(const Pose &p) {
    auto r = p.rot();
    auto t = p.t();
    J rows = J::array();
    for (int i = 0; i < 3; i++)
        rows.push_back({r(i, 0), r(i, 1), r(i, 2), t[i]});
    rows.push_back({0, 0, 0, 1});
    return rows;
}
Pose decode(const J &m) {
    R r;
    V t;
    for (int i = 0; i < 3; ++i) {
        for (int j = 0; j < 3; ++j)
            r(i, j) = m.at(i).at(j);
        t[i] = m.at(i).at(3);
    }
    require(norm(r * r.t() - R::eye()) < 1e-8 && cv::determinant(r) > 0 && std::isfinite(norm(t)),
            "invalid transform");
    return {logRotation(r), t};
}
double quantile(vector<double> v, double fraction) {
    std::sort(v.begin(), v.end());
    double idx = fraction * (v.size() - 1);
    size_t i = size_t(idx);
    return v[i] + (idx - i) * (v[size_t(std::ceil(idx))] - v[i]);
}
Pose gridReversal(const View &v) {
    auto sum = v.x.front() + v.x.back();
    return Pose({0, 0, CV_PI}, {sum[0], sum[1], 0});
}
Observation readObservation(const J &o, const J &target, bool review, const Camera &k) {
    Observation obs;
    auto &v = obs.view;
    v.id = o.at("frame_id");
    if (!review && (!o.contains("target_check") || o.at("target_check").at("usable_for_rig") != true ||
                    o.at("pose_frame") != "T_camera_board"))
        return obs;
    if (!o.at("selected").is_null() && (review || o.at("usable_for_rig") == true)) {
        auto &candidate = o.at("candidates").at(o.at("selected").get<size_t>());
        obs.pose = decode(candidate.at("matrix"));
        obs.rms = candidate.at("rms_px");
    }
    std::set<int> ids;
    for (auto &p : o.at("points")) {
        auto &x = p.at("xyz_m"), &uv = p.at("uv");
        int id = p.at("id");
        require(ids.insert(id).second, "duplicate board point");
        v.p.emplace_back(uv.at(0).get<double>(), uv.at(1).get<double>());
        v.x.emplace_back(x.at(0).get<double>(), x.at(1).get<double>(), x.at(2).get<double>());
        v.ids.push_back(id);
    }
    if (v.p.size() < 6)
        return {};
    if (review) {
        // Only for an unmarked rectangular grid in a roughly parallel, upright public photo pair.
        // Establish each image's ordering independently, before any prediction.
        int cols = target.at("cols"), rows = target.at("rows");
        if (cols == rows || int(v.p.size()) != cols * rows)
            return {};
        for (int i = 0; i < rows * cols; i++)
            require(v.ids[i] == i, "unordered grid");
        auto dx = v.p[cols - 1] - v.p.front(), dy = v.p[(rows - 1) * cols] - v.p.front();
        if (std::abs(dx.x) <= std::abs(dx.y) || dx.x * dy.y <= 0)
            return {};
        if (dx.x < 0) {
            obs.flipped = true;
            std::reverse(v.p.begin(), v.p.end());
            if (obs.pose) {
                obs.pose = compose(*obs.pose, gridReversal(v));
            }
        }
    }
    for (auto p : v.p) {
        V ray;
        if (!k.ray(p, ray))
            return {};
    }
    return obs;
}
} // namespace studio::rig
