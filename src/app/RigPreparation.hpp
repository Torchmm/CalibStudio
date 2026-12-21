#pragma once
#include "core/Types.hpp"
namespace studio {
mono::J prepareRig(const mono::fs::path &manifest, const mono::fs::path &output, const mono::fs::path &reuse,
                   mono::Job &job);
mono::J readRig(const mono::fs::path &folder);
} // namespace studio
