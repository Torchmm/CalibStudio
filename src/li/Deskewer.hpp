#pragma once
#include "ScanOdometry.hpp"
#include "trajectory/Spline.hpp"
#include <map>
namespace studio::li {
struct Return {
    CloudPoint raw;
    V world, ref, uncompensated, origin;
};
struct Surfel {
    int count = 0;
    V normal{}, center{};
    R moment = R::zeros();
    std::set<int> sources;
    double sigma = 0, cell = 0;
};
struct SurfelMap {
    using Key = std::array<int, 3>;
    struct Level {
        double cell;
        std::map<Key, Surfel> patches;
    };
    vector<Level> levels;
    explicit SurfelMap(vector<double>);
    void insert(int scan, V point);
    void finish();
    const Surfel *match(int scan, V point, V origin) const;
};
vector<Return> deskew(const Scan &, const trajectory::Spline &, Pose mount, Ns delta, Job &);
struct Link {
    int scan;
    size_t point;
    V normal, center;
    double before, after, sigma, cell;
    std::set<int> sources;
};
using Sweeps = vector<vector<Return>>;
vector<Link> associate(const Sweeps &, const std::set<int> &query, const std::set<int> &reference, Job &, int context = 4);
J summarize(const vector<Link> &);
trajectory::Spline curveFromSeed(const J &, const Pose &, Ns, int stepMs);
J compensate(const J &seed, const fs::path &base, const fs::path &dest, Job &);
J read(const fs::path &);
} // namespace studio::li
