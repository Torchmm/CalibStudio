#pragma once
#include "lvi/MotionProjection.hpp"
namespace studio::external {
mono::J read(const mono::fs::path &);
lvi::ProjectionReview replay(const mono::J &, const mono::J &, const mono::J &, const mono::fs::path &,
                             mono::Job &);
} // namespace studio::external
