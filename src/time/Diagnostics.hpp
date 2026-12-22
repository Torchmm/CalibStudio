#pragma once
#include "streams/CsvReader.hpp"
namespace studio {
std::string eventNames(unsigned flags);
void diagnose(ImuChannel &channel, mono::Job &job);
struct Channels {
    std::vector<ImuChannel> streams;
    mono::J report;
};
Channels analyzeChannels(const mono::J &config, const mono::fs::path &base, mono::Job &job);
void saveChannels(const Channels &, const mono::fs::path &, mono::Job &);
} // namespace studio
