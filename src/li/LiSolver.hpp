#pragma once
#include "Deskewer.hpp"
#include "trajectory/ImuFactors.hpp"
namespace studio::li {
using namespace trajectory;
// Additional calibrated sensors can attach factors to the same path at each re-association.
struct Extension {
    virtual ~Extension() = default;
    string omit;
    using ParametersByName = std::map<string, double *>;
    using Join = std::function<J(ceres::Problem &, ParametersByName)>;
    Join join;
    virtual void identify(ParametersByName &) {}
    struct Record {
        ceres::ResidualBlockId block;
        string role;
        Ns time;
        int index;
    };
    vector<Record> factors;
    virtual void evaluate(ceres::Problem &, Spline &, J &summary, Job &) = 0;
    virtual void interest(vector<double *> &, vector<double> &) = 0;
    virtual void attach(ceres::Problem &, Spline &, int pass, Job &) = 0;
    virtual J report(const Spline &, Job &) = 0;
};
J solve(const J &seed, const fs::path &base, Job &, Extension *extension = nullptr);
J information(ceres::Problem &, const vector<double *> &interest, const vector<double> &scales);
} // namespace studio::li
