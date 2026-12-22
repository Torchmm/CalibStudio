#pragma once
#include "time/LagSearch.hpp"
namespace studio::vi {
mono::J align(const mono::J &lag, const ImuChannel &, mono::Job &);
mono::J seed(const mono::J &, const mono::fs::path &, mono::Job &);
void saveSeed(const mono::J &, const mono::fs::path &, mono::Job &);
} // namespace studio::vi
