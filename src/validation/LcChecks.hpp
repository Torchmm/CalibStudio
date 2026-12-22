#pragma once
#include "lc/LcSolver.hpp"
namespace studio::lc {
J check(const J &extraction, const J &solution, const fs::path &destination, Job &);
J readCheck(const fs::path &);
} // namespace studio::lc
