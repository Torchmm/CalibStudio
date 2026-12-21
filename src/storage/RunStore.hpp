#pragma once
#include "core/CalibrationService.hpp"
namespace studio {
mono::J recoverRuns(const mono::fs::path &project);
mono::J publishRun(const mono::fs::path &project, const mono::Request &input, const mono::RunSet &result,
                   const mono::J &environment, mono::Job &job);
void copyPublished(const mono::fs::path &from, const mono::fs::path &to);
} // namespace studio
