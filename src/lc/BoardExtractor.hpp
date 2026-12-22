#pragma once
#include "streams/PcdReader.hpp"
namespace studio::lc {
mono::J planes(const ScanInput &, cv::Size2d extent, double distance, const mono::J &options, mono::Job &);
mono::J extract(const mono::J &, const mono::fs::path &, mono::Job &);
void save(const mono::J &, const mono::fs::path &, mono::Job &);
mono::J load(const mono::fs::path &);
} // namespace studio::lc
