#pragma once
#include "RigInitializer.hpp"
namespace studio {
mono::J solveRig(const mono::J &, const mono::string &, bool, const rig::Options &, const mono::J &priors,
                 mono::Job &);
void saveRig(const mono::J &, const mono::fs::path &, mono::Job &);
} // namespace studio
