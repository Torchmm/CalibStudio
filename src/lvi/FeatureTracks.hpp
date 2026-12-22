#pragma once
#include "JointInitializer.hpp"
namespace studio::lvi {
struct Bearing {
    P px;
    V ray;
    int sequence;
    bool held;
};
struct Tracks {
    J frames = J::array();
    std::map<int, vector<Bearing>> observations;
};
Tracks trackImages(const J &, const fs::path &, Ns, Ns, Job &);
struct Ray {
    V center, direction;
};
bool triangulate(const vector<Ray> &, V &point, double &parallax);
J naturalSeed(const J &, const fs::path &, Job &);
} // namespace studio::lvi
