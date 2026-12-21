#include "FrameGraph.hpp"
#include <queue>
#include <stdexcept>
#include <cmath>
namespace studio {
namespace {
void require(bool ok, const char *reason) {
    if (!ok)
        throw std::invalid_argument(reason);
}
} // namespace
FrameId::FrameId(std::string id) : name(std::move(id)) {
    require(name.find_first_not_of(" \r\t\n") != std::string::npos, "empty coordinate frame");
}
SE3d::SE3d(FrameId to, FrameId from, Eigen::Quaterniond rotation, Eigen::Vector3d translationMeters)
    : target(std::move(to)), source(std::move(from)), q(rotation), t(translationMeters) {
    require(q.coeffs().allFinite() && t.allFinite() && std::abs(q.norm() - 1.) <= 1e-10,
            "expected finite pose and unit quaternion");
    q.normalize();
    if (q.w() < 0)
        q.coeffs() *= -1;
}
SE3d SE3d::fromMatrix(FrameId to, FrameId from, const Eigen::Matrix4d &m) {
    Eigen::Matrix3d r = m.topLeftCorner<3, 3>();
    require(m.allFinite() && (m.row(3) - Eigen::RowVector4d(0, 0, 0, 1)).norm() <= 1e-12,
            "invalid homogeneous matrix");
    require((r.transpose() * r - Eigen::Matrix3d::Identity()).norm() <= 1e-10 &&
                std::abs(r.determinant() - 1) <= 1e-10,
            "expected proper rotation (det=+1)");
    return SE3d(to, from, Eigen::Quaterniond(r), m.topRightCorner<3, 1>());
}
Eigen::Matrix4d SE3d::matrix() const {
    Eigen::Matrix4d m = Eigen::Matrix4d::Identity();
    m.topLeftCorner<3, 3>() = q.toRotationMatrix();
    m.topRightCorner<3, 1>() = t;
    return m;
}
Eigen::Vector3d SE3d::apply(const Eigen::Vector3d &point) const {
    Eigen::Vector3d out = q * point + t;
    require(out.allFinite(), "non-finite point");
    return out;
}
SE3d SE3d::inverse() const {
    return {source, target, q.conjugate(), -(q.conjugate() * t)};
}
SE3d SE3d::operator*(const SE3d &rhs) const {
    require(source == rhs.target, "coordinate frames do not connect");
    return {target, rhs.source, q * rhs.q, apply(rhs.t)};
}
double SE3d::angleTo(const SE3d &other) const {
    require(target == other.target && source == other.source, "inconsistent pose references");
    return q.angularDistance(other.q);
}
void FrameGraph::add(const SE3d &edge) {
    require(!(edge.to() == edge.from()), "self edge");
    edges[edge.to()].push_back(edge);
    edges[edge.from()].push_back(edge.inverse());
}
std::map<FrameId, SE3d> FrameGraph::relativeTo(FrameId reference) const {
    require(edges.count(reference), "unknown reference frame");
    std::map<FrameId, SE3d> poses;
    poses.emplace(reference,
                  SE3d(reference, reference, Eigen::Quaterniond::Identity(), Eigen::Vector3d::Zero()));
    std::queue<FrameId> todo;
    todo.push(reference);
    while (!todo.empty()) {
        auto frame = todo.front();
        todo.pop();
        for (const auto &edge : edges.at(frame)) {
            auto pose = poses.at(frame) * edge;
            auto [it, inserted] = poses.emplace(edge.from(), pose);
            if (inserted)
                todo.push(edge.from());
            else
                require(it->second.angleTo(pose) <= 1e-9 &&
                            (it->second.translation() - pose.translation()).norm() <= 1e-9,
                        "inconsistent transform cycle");
        }
    }
    require(poses.size() == edges.size(), "disconnected frame graph");
    return poses;
}
double lengthScale(const std::string &unit) {
    if (unit == "m")
        return 1;
    if (unit == "mm")
        return .001;
    if (unit == "cm")
        return .01;
    throw std::invalid_argument("expected m, cm or mm");
}
double angularRateScale(const std::string &unit) {
    if (unit == "rad/s")
        return 1;
    if (unit == "deg/s")
        return std::acos(-1.) / 180;
    throw std::invalid_argument("expected rad/s or deg/s");
}
double accelerationScale(const std::string &unit) {
    if (unit == "m/s^2" || unit == "m/s²")
        return 1;
    if (unit == "g")
        return 9.80665;
    throw std::invalid_argument("expected m/s^2 or g");
}
} // namespace studio
