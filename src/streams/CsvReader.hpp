#pragma once
#include "core/Types.hpp"
#include "time/ClockMap.hpp"
namespace studio {
struct ImuRow {
    Ns time = 0;
    std::optional<Ns> host;
    mono::V gyro{}, accel{}, visual{};
    std::optional<double> temperature;
    std::string status;
    size_t line = 0, segment = 0;
    unsigned flags = 0;
};
struct ImuChannel {
    std::vector<ImuRow> rows;
    mono::J info;
    mono::fs::path source;
    bool acceleration = false, paired = false;
    double gyroLimit = 0, accelLimit = 0, expectedHz = 0;
};
ImuChannel readCsv(const mono::J &spec, const mono::fs::path &base, mono::Job &job);
} // namespace studio
