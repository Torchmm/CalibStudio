#pragma once
#include "core/Types.hpp"
#include "time/ClockMap.hpp"
namespace studio::capture {
using namespace mono;
using Visitor = std::function<void(const J &, const string &)>;
J devices();
J record(const J &spec, const fs::path &dir, std::istream &, Job &);
J inspect(const fs::path &dir, Job &, Visitor visitor = {});
J recover(const fs::path &dir, const fs::path &dest, Job &);
} // namespace studio::capture
