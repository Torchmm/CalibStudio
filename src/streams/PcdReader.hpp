#pragma once
#include "core/Types.hpp"
#include "time/ClockMap.hpp"
namespace studio {
struct CloudPoint {
    mono::V xyz{};
    std::optional<double> intensity;
    std::optional<unsigned> ring, tag;
    std::optional<Ns> raw, time;
    size_t index = 0;
};
struct ScanInput {
    std::string id;
    std::optional<Ns> stamp;
    std::vector<CloudPoint> points;
};
using ScanConsumer = std::function<void(ScanInput &&)>;
void decodeCloud(const mono::J &, const mono::fs::path &, mono::Job &, const ScanConsumer &);
mono::J indexCloud(const mono::J &, const mono::fs::path &base, const mono::fs::path &dest, mono::Job &);
mono::J openCloud(const mono::fs::path &);
std::vector<CloudPoint> cloudBlock(const mono::fs::path &, const mono::J &, size_t scan, size_t block,
                                   mono::Job &);
mono::J describePoint(const CloudPoint &);
} // namespace studio
