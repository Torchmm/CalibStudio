#pragma once
#include "li/LiSolver.hpp"
namespace studio::validation {
using namespace mono;
J marginal(ceres::Problem &, const vector<double *> &, const vector<double> &,
           const vector<ceres::ResidualBlockId> &);
J diagnose(const J &, const J &, const vector<string> &, const J &);
J excitation(const vector<V> &omega, const vector<V> &velocity, const vector<V> &normals);
J report(const J &run, const J &priors);
J inspectScene(const J &, const fs::path &, Job &);
} // namespace studio::validation
