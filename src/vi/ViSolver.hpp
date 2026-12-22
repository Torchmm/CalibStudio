#pragma once
#include "HandEyeSeed.hpp"
#include "models/CameraModel.hpp"
namespace studio::vi {
mono::J solveMotion(const mono::J &seed, const mono::Camera &, const ImuChannel &, const mono::J &options,
                    mono::Job &);
mono::J solve(const mono::J &config, const mono::fs::path &base, mono::Job &);
void save(const mono::J &, const mono::fs::path &, mono::Job &);
} // namespace studio::vi
