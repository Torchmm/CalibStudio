#pragma once
#include <Eigen/Geometry>
#include <map>
#include <string>
#include <vector>

namespace studio {
struct FrameId {
    std::string name;
    explicit FrameId(std::string id);
    bool operator<(const FrameId &b) const { return name < b.name; }
    bool operator==(const FrameId &b) const { return name == b.name; }
};
class SE3d {
  public:
    SE3d(FrameId to, FrameId from, Eigen::Quaterniond q, Eigen::Vector3d translationMeters);
    static SE3d fromMatrix(FrameId to, FrameId from, const Eigen::Matrix4d &matrix);
    const FrameId &to() const { return target; }
    const FrameId &from() const { return source; }
    const Eigen::Quaterniond &rotation() const { return q; }
    const Eigen::Vector3d &translation() const { return t; }
    Eigen::Matrix4d matrix() const;
    Eigen::Vector3d apply(const Eigen::Vector3d &point) const;
    SE3d inverse() const;
    SE3d operator*(const SE3d &rhs) const;
    double angleTo(const SE3d &other) const;

  private:
    FrameId target, source;
    Eigen::Quaterniond q;
    Eigen::Vector3d t;
};
class FrameGraph {
  public:
    void add(const SE3d &edge);
    std::map<FrameId, SE3d> relativeTo(FrameId reference) const;

  private:
    std::map<FrameId, std::vector<SE3d>> edges;
};
double lengthScale(const std::string &unit);
double angularRateScale(const std::string &unit);
double accelerationScale(const std::string &unit);
} // namespace studio
