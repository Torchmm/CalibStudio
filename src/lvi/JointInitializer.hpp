#pragma once
#include "li/Deskewer.hpp"
#include "streams/CsvReader.hpp"
namespace studio::lvi {
using namespace mono;
void checkRig(const J &);
J alignSessions(const J &visual, const J &laser, const ImuChannel &imu, Job &);
J initialize(const J &cfg, const fs::path &base, Job &);
void save(const J &result, const fs::path &dest, Job &);
J read(const fs::path &folder);
} // namespace studio::lvi
