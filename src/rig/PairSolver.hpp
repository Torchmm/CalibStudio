#pragma once
#include "core/Types.hpp"
namespace studio {
// A zero comparison length means no physical measurement was supplied.
mono::J solvePair(const mono::J &snapshot, bool datasetReview, double measuredMm, mono::Job &);
void exportPair(const mono::J &result, const mono::fs::path &output, mono::Job &);
} // namespace studio
