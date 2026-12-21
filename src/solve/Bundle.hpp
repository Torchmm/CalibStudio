#pragma once
#include "Wide.hpp"
namespace mono {
Seed solve(const Request &, int, Job &, J &);
bool refine(Seed &, const Views &, int, const Request &, Job &, J &);
} // namespace mono
