#pragma once
#include "solve/Bundle.hpp"
namespace studio {
struct BoardFit {
    mono::Pose pose;
    double rms;
    size_t points;
    mono::J document() const;
};
mono::vector<BoardFit> estimateBoardPose(const mono::Camera &, int width, int height, const mono::View &,
                                         mono::Job &);
} // namespace studio
