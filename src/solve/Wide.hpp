#pragma once
#include "Solver.hpp"
namespace mono {
vector<Pose> boardCandidates(const View &, const Camera &);
bool boardPose(const View &, const Camera &, Pose &);
vector<Seed> initialize(const Views &, int, const Request &, Job &, J &, bool fish = true);
} // namespace mono
