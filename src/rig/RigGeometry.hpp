#pragma once
#include "solve/Solver.hpp"
#include <optional>
#include <algorithm>
namespace studio::rig {
using namespace mono;
void require(bool, const string &);
V logRotation(const R &);
Pose compose(const Pose &, const Pose &);
Pose inverse(const Pose &);
Pose gridReversal(const View &);
J matrix(const Pose &);
Pose decode(const J &);
double quantile(vector<double>, double);
struct Observation {
    View view;
    std::optional<Pose> pose;
    double rms = 0;
    bool flipped = false;
    size_t index = 0;
};
Observation readObservation(const J &, const J &, bool, const Camera &);
template <class Group>
// Iterate a weighted geometric median on translation and in the tangent space of SO(3).
Pose center(const vector<Group> &groups) {
    auto r = groups.front().relative.rot();
    V t{};
    for (auto &g : groups)
        t += g.relative.t() / double(groups.size());
    for (int it = 0; it < 60; ++it) {
        V dr{}, dt{};
        double wr = 0, wt = 0;
        for (auto &g : groups) {
            V a = logRotation(g.relative.rot() * r.t()), b = g.relative.t() - t;
            double u = g.weight / std::max(1e-6, norm(a)), v = g.weight / std::max(1e-7, norm(b));
            dr += a * u;
            dt += b * v;
            wr += u;
            wt += v;
        }
        dr /= wr;
        dt /= wt;
        r = Pose(dr, {}).rot() * r;
        t += dt;
        if (norm(dr) + norm(dt) < 1e-10)
            break;
    }
    return {logRotation(r), t};
}
} // namespace studio::rig
