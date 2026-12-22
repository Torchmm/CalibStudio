#pragma once
#include "RigInitializer.hpp"
#include <ceres/ceres.h>
namespace studio::rig {
struct Column {
    string label;
    double scale, sigma = 0;
};
struct Variables {
    vector<Column> columns;
    std::map<string, int> poseOffset;
    std::map<string, std::map<int, int>> intrinsics;
    void configure(ceres::Problem &, Dataset &, const string &, const J &);
    J information(const cv::Mat &reduced, bool priors) const;
};
} // namespace studio::rig
