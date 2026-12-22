#pragma once
#include "rig/StereoRectifier.hpp"
namespace studio {
struct RigCheck {
    mono::J report;
    StereoMap rect;
    cv::Mat render(const mono::J &rig, const mono::fs::path &root, size_t group, int side) const;
};
RigCheck checkRig(const mono::J &rig, const mono::J &bundle, const mono::string &first,
                  const mono::string &second, double measuredMm, mono::Job &);
void saveChecks(const RigCheck &, const mono::J &, const mono::fs::path &root, const mono::fs::path &output,
                mono::Job &);
} // namespace studio
