#pragma once
#include "RigGeometry.hpp"
namespace studio {
struct StereoMap {
    mono::Camera camera[2];
    mono::R rotation[2];
    cv::Matx44d Q{};
    cv::Mat map[2], mask[2], common;
    mono::J spec;
    double focal = 0, cx = 0, cy = 0;
    bool ready() const { return !common.empty(); }
    std::optional<mono::P> pixel(int side, mono::P raw) const;
    cv::Mat remap(int side, const cv::Mat &) const;
};
StereoMap rectifyStereo(const mono::Camera &, const mono::Camera &, cv::Size, cv::Size,
                        const mono::Pose &rightFromLeft, mono::Job &);
} // namespace studio
