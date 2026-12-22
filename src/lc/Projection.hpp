#pragma once
#include "models/CameraModel.hpp"
namespace studio::lc {
using namespace mono;
struct Hit {
    size_t index;
    P uv;
    double depth;
};
struct Projection {
    vector<Hit> visible;
    J stats;
};
Projection project(const Camera &, cv::Size, const vector<V> &, Job &, const cv::Mat &mask = {});
} // namespace studio::lc
