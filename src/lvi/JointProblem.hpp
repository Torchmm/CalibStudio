#pragma once
#include "JointInitializer.hpp"
#include "li/LiSolver.hpp"
#include "vi/CameraSplineFactor.hpp"
namespace studio::lvi {
using namespace trajectory;
class JointProblem : public li::Extension {
  public:
    explicit JointProblem(const J &seed);
    void attach(ceres::Problem &, Spline &, int, Job &) override;
    void evaluate(ceres::Problem &, Spline &, J &, Job &) override;
    void interest(vector<double *> &, vector<double> &) override;
    J report(const Spline &, Job &) override;

  private:
    const J &seed;
    Camera k;
    Quatd ic;
    Vec3 t;
    double shift = 0, sigma = 0;
    Ns lo = 0, hi = 0;
    bool fixed = false;
    int passes = 0;
    std::set<int> train, held;
    string reference = "camera";
    vector<vi::Member> members;
    void identify(ParametersByName &) override;
    void prepareMembers();
    void addMembers(ceres::Problem &, Spline &, int, Job &);
    J memberReport(const Spline &, const J &) const;
    J graph;
    std::map<int, Vec3> landmarks;
    void attachTracks(ceres::Problem &, Spline &, int, Job &);
    Pose mount() const;
    J pixelErrors(const Spline &, const std::set<int> &) const;
};
J solveOne(const J &, const fs::path &, Job &, li::Extension::Join);
J multiSession(const J &, const fs::path &, Job &);
J solve(const J &cfg, const fs::path &base, Job &);
} // namespace studio::lvi
