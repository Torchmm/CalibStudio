#pragma once
#include "streams/CsvReader.hpp"
namespace studio {
struct MotionRate {
    Ns begin, end;
    mono::V omega;
};
struct VisualMotion {
    std::vector<MotionRate> rates;
    mono::J frames = mono::J::array();
};
VisualMotion boardRates(const mono::J &, const mono::fs::path &, mono::Job &);
mono::J searchLag(const ImuChannel &, const VisualMotion &, const mono::J &options, mono::Job &);
mono::J timeCheck(const mono::J &request, const mono::fs::path &base, mono::Job &);
void saveLag(const mono::J &, const mono::fs::path &, mono::Job &);
} // namespace studio
