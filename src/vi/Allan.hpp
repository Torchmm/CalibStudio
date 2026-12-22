#pragma once
#include "streams/CsvReader.hpp"
namespace studio {
mono::J allanAxis(const std::vector<double> &, double dt, mono::Job &);
mono::J noiseReport(const ImuChannel &, const mono::J &options, mono::Job &);
mono::J importNoise(const mono::J &profile);
void saveNoise(const mono::J &, const mono::fs::path &, mono::Job &);
} // namespace studio
