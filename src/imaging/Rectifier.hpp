#pragma once
#include "models/CameraModel.hpp"
namespace mono {
struct Map {
    cv::Mat xy, mask;
    J spec;
    cv::Mat apply(const cv::Mat &) const;
};
Map rectifyMap(Camera, int, int, double hfov = 90, double yaw = 0, double pitch = 0, double circle = 0);
} // namespace mono
