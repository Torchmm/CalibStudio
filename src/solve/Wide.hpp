#pragma once
#include "Solver.hpp"
namespace mono {
bool boardPose(const View &, const Camera &, Pose &);
vector<Seed> initialize(const Views &, int, const Request &, Job &, J &, bool fish = true);
} // namespace mono
