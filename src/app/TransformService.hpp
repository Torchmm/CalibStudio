#pragma once
#include "core/Types.hpp"
namespace studio {
// Derive values from explicitly supplied transforms and clocks. No estimation or publication.
mono::J deriveTransforms(const mono::J &config);
} // namespace studio
