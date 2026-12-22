#pragma once
#include "core/Types.hpp"
namespace studio {
mono::J changeReference(const mono::J &solution, const mono::string &reference);
mono::J rigExport(const mono::J &solution, const mono::string &reference, const mono::string &from,
                  const mono::string &to);
void exportTransforms(const mono::J &transforms, const mono::fs::path &output, mono::Job &);
mono::J readBundle(const mono::fs::path &directory, const mono::J &snapshot);
} // namespace studio
