#pragma once
#include "BoardExtractor.hpp"
#include "rig/RigGeometry.hpp"
namespace studio::lc {
using namespace mono;
struct Pair {
    string id;
    V nC, nL, cC, cL;
    double dC, dL, weight;
    bool corrected;
    const J *row;
};
struct Seed {
    Pose pose;
    double condition = 0;
    vector<int> accepted;
    J surface;
};
V vec(const J &);
Pair pair(const J &);
Seed initialize(const vector<Pair> &, double h, Job &);
J solve(const J &, Job &);
} // namespace studio::lc
