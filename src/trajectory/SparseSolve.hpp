#pragma once
#include "core/Types.hpp"
#include <ceres/problem.h>
namespace studio::trajectory {
mono::J minimize(ceres::Problem &, int iterations, mono::Job &);
}
