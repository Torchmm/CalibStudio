#pragma once
#include "core/CalibrationService.hpp"

namespace studio {
using Paths = mono::vector<mono::fs::path>;
mono::string hashFile(const mono::fs::path &, mono::Job &);
// GUI paths are absolute. Project paths are relative to the manifest when possible.
mono::J relocateCatalog(mono::J data, const mono::fs::path &from, const mono::fs::path &to);
mono::J scanInputs(const Paths &, mono::Job &);
mono::J inputSummary(const mono::J &catalog);
mono::Request indexImages(const mono::J &catalog, mono::BoardSpec board, mono::Job &job);
mono::J importImages(const mono::fs::path &config, const mono::fs::path &project, bool preview,
                     mono::Job &job);
} // namespace studio
