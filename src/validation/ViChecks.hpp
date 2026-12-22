#pragma once
#include "core/Types.hpp"
namespace studio::vi {
struct Perturbation {
    mono::V degrees{}, mm{};
    double ms = 0;
};
mono::J readResult(const mono::fs::path &);
mono::J channelsForReview(const mono::J &);
mono::J check(const mono::J &, const mono::J &other = {}, std::string camera = {}, Perturbation = {});
mono::J traces(const mono::J &, bool holdout);
} // namespace studio::vi
