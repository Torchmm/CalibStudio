#pragma once
#include "models/CameraModel.hpp"
namespace mono {
using R = cv::Matx33d;
struct Pose {
    std::array<double, 6> a{};
    Pose() = default;
    Pose(V r, V t) : a{r[0], r[1], r[2], t[0], t[1], t[2]} {}
    V t() const { return {a[3], a[4], a[5]}; }
    R rot() const {
        R r;
        cv::Rodrigues(V(a[0], a[1], a[2]), r);
        return r;
    }
};
struct View {
    string id;
    vector<V> x;
    vector<P> p;
    vector<int> ids;
};
using Views = vector<View>;
View view(const Frame &, BoardSpec, int fold = -1);
Views training(const Request &);
struct Seed {
    Camera k;
    vector<Pose> poses;
    bool manual = false;
    string source;
};
double score(const Seed &, const Views &, double huber = 0);
Seed opencvSeed(const Views &, int, const Request &, Job &, J &);
} // namespace mono
