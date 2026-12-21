#pragma once
#include "jobs/RunQueue.hpp"
namespace studio {
mono::Request loadProjectInput(const mono::fs::path &, mono::Job &);
mono::J inspectMono(const mono::Request &, const mono::vector<mono::string> &);
mono::RunSet solveMono(const mono::Request &, const mono::vector<mono::string> &, const mono::string &,
                       mono::Job &);
} // namespace studio
