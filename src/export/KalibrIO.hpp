#pragma once
#include "solve/Solver.hpp"
namespace studio::kalibr {
mono::J exportCamera(const mono::Camera &, int, int, const mono::Pose &, double);
mono::Camera parseCamera(const mono::J &);
mono::J exchange(const mono::fs::path &, const mono::fs::path &, mono::Job &);
mono::J compare(const mono::fs::path &, const mono::fs::path &, const mono::fs::path &, mono::Job &);
} // namespace studio::kalibr
