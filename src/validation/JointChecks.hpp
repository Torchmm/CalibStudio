#pragma once
#include "lvi/MotionProjection.hpp"
namespace studio::lvi {
J assess(const J &run, const J &options, const fs::path &base, Job &);
J pack(const J &run, const J &options, const fs::path &base, const fs::path &dest, Job &);
J packCheck(const fs::path &input, const fs::path &config, const fs::path &dest, Job &);
J readCheck(const fs::path &dir, const fs::path &source, Job &);
} // namespace studio::lvi
