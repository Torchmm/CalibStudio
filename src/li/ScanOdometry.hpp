#pragma once
#include "rig/RigGeometry.hpp"
#include "streams/PcdReader.hpp"
namespace studio::li {
using namespace mono;
struct Scan {
    string id;
    Ns stamp = 0;
    vector<CloudPoint> points;
};
struct Registration {
    bool ok = false;
    Pose pose;
    J data;
};
Registration registerScans(const Scan &target, const Scan &source, Pose initial, Job &);
vector<CloudPoint> thin(const vector<CloudPoint> &, double cell);
vector<Scan> readScans(const J &, const fs::path &, Job &, double cell = .06);
J seed(const J &, const fs::path &, Job &);
void publish(const J &, const fs::path &, Job &);
} // namespace studio::li
