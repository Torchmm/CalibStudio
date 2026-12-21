#pragma once
#include <cstdint>
#include <map>
#include <optional>
#include <string>
namespace studio {
using Ns = std::int64_t;
Ns parseTime(const std::string &decimal, const std::string &unit = "ns");
Ns addNs(Ns a, Ns b);
Ns subtractNs(Ns a, Ns b);
double secondsSince(Ns stamp, Ns origin);
struct ClockId {
    std::string name;
    bool operator<(const ClockId &other) const { return name < other.name; }
    bool operator==(const ClockId &other) const { return name == other.name; }
};
enum class TimeMeaning { Instant, ExposureStart, ExposureMid, ExposureEnd, Unknown, Presentation };
struct Stamp {
    ClockId clock;
    std::string segment;
    std::optional<Ns> raw, trigger, driver, host, exposure;
    TimeMeaning meaning = TimeMeaning::Unknown;
    bool compensated = false, midpointApplied = false;
};
struct Segment {
    ClockId clock;
    std::string id, source;
    Ns anchor = 0, epochOffset = 0, driverOffset = 0, residual = 0, uncertainty = 0;
    std::optional<Ns> first, last;
    // Integer parts per billion retain 0.001 ppm resolution without multiplying absolute epochs.
    int driftPpb = 0;
    bool driftVerified = false;
};
struct MappedTime {
    Ns reference, total, downstream, midpoint, drift;
};
class ClockMap {
  public:
    explicit ClockMap(ClockId reference);
    void add(Segment segment);
    MappedTime map(const Stamp &stamp) const;
    Ns toRaw(ClockId clock, const std::string &segment, Ns referenceTime) const;

  private:
    ClockId reference;
    std::map<std::pair<ClockId, std::string>, Segment> segments;
    const Segment &lookup(ClockId clock, const std::string &segment) const;
};
class SegmentTracker {
    std::optional<Ns> lastStamp, lastTrigger;
    size_t index = 0;

  public:
    size_t observe(std::optional<Ns> stamp, std::optional<Ns> triggerId, bool restart = false);
};
} // namespace studio
