#include "ClockMap.hpp"
#include <charconv>
#include <limits>
#include <stdexcept>
#include <cmath>
namespace studio {
namespace {
constexpr Ns lo = std::numeric_limits<Ns>::min(), hi = std::numeric_limits<Ns>::max();
void require(bool ok, const char *reason) {
    if (!ok)
        throw std::invalid_argument(reason);
}
bool supports(const Segment &s, Ns raw) {
    return (!s.first || raw >= *s.first) && (!s.last || raw <= *s.last);
}
Ns fixed(const Segment &s) {
    return addNs(addNs(s.epochOffset, s.driverOffset), s.residual);
}
Ns drift(const Segment &s, Ns raw) {
    if (!s.driftPpb)
        return 0;
    constexpr Ns scale = 1000000000;
    auto elapsed = subtractNs(raw, s.anchor);
    auto fractional = (elapsed % scale) * s.driftPpb;
    return (elapsed / scale) * s.driftPpb + (fractional + (fractional < 0 ? -scale / 2 : scale / 2)) / scale;
}
Ns midpoint(const Stamp &t) {
    require(t.meaning != TimeMeaning::Unknown && t.meaning != TimeMeaning::Presentation,
            "no acquisition timestamp");
    require(!t.midpointApplied || t.meaning == TimeMeaning::ExposureMid,
            "midpoint correction already applied");
    require(!t.exposure || *t.exposure >= 0, "negative exposure");
    if (t.meaning == TimeMeaning::ExposureStart || t.meaning == TimeMeaning::ExposureEnd) {
        require(t.exposure && *t.exposure > 0, "missing exposure duration");
        Ns half = *t.exposure / 2 + *t.exposure % 2;
        return t.meaning == TimeMeaning::ExposureStart ? half : -half;
    }
    return 0;
}
} // namespace
Ns addNs(Ns a, Ns b) {
    if ((b > 0 && a > hi - b) || (b < 0 && a < lo - b))
        throw std::overflow_error("nanosecond sum overflow");
    return a + b;
}
Ns subtractNs(Ns a, Ns b) {
    if ((b < 0 && a > hi + b) || (b > 0 && a < lo + b))
        throw std::overflow_error("nanosecond difference overflow");
    return a - b;
}
double secondsSince(Ns stamp, Ns origin) {
    return double(subtractNs(stamp, origin)) * 1e-9;
}
Ns parseTime(const std::string &decimal, const std::string &unit) {
    int digits = unit == "s" ? 9 : unit == "ms" ? 6 : unit == "us" ? 3 : unit == "ns" ? 0 : -1;
    require(digits >= 0 && !decimal.empty(), "invalid time or unit");
    auto dot = decimal.find('.');
    std::string integer = decimal.substr(0, dot);
    auto fraction = dot == std::string::npos ? std::string{} : decimal.substr(dot + 1);
    require(!integer.empty() && integer != "-" && (dot == std::string::npos || !fraction.empty()) &&
                fraction.size() <= size_t(digits) &&
                fraction.find_first_not_of("0123456789") == std::string::npos,
            "invalid decimal time");
    integer += fraction + std::string(size_t(digits) - fraction.size(), '0');
    Ns value;
    auto end = integer.data() + integer.size();
    auto parsed = std::from_chars(integer.data(), end, value);
    require(parsed.ec == std::errc{} && parsed.ptr == end, "expected signed int64 nanoseconds");
    return value;
}
ClockMap::ClockMap(ClockId ref) : reference(std::move(ref)) {
    require(!reference.name.empty(), "missing reference clock");
}
void ClockMap::add(Segment s) {
    require(!s.clock.name.empty() && !s.id.empty() && !s.source.empty(),
            "clock, segment and source required");
    require(s.uncertainty >= 0 && (!s.first || !s.last || *s.first <= *s.last), "invalid clock support");
    require(!s.driftPpb || s.driftVerified, "drift requires prior window verification");
    require(s.driftPpb >= -10000000 && s.driftPpb <= 10000000,
            "drift outside supported range (+/-10000 ppm)");
    if (s.clock == reference)
        require(!s.epochOffset && !s.driverOffset && !s.residual && !s.driftPpb,
                "reference clock must be fixed");
    fixed(s);
    require(segments.emplace(std::make_pair(s.clock, s.id), s).second, "duplicate clock segment");
}
const Segment &ClockMap::lookup(ClockId clock, const std::string &id) const {
    auto it = segments.find({clock, id});
    require(it != segments.end(), "unknown clock segment");
    return it->second;
}
MappedTime ClockMap::map(const Stamp &stamp) const {
    require(!stamp.compensated, "cannot compensate a reference timestamp twice");
    require(stamp.raw.has_value(), "missing raw device time");
    auto &s = lookup(stamp.clock, stamp.segment);
    Ns raw = *stamp.raw;
    require(supports(s, raw), "timestamp outside segment");
    if (stamp.driver)
        require(*stamp.driver == addNs(raw, s.driverOffset), "inconsistent driver timestamp");
    Ns mid = midpoint(stamp);
    // The affine map acts on the sample instant, after converting the exposure reference.
    Ns skew = drift(s, addNs(raw, mid));
    Ns total = addNs(fixed(s), addNs(mid, skew));
    return {addNs(raw, total), total, stamp.driver ? subtractNs(total, s.driverOffset) : total, mid, skew};
}
Ns ClockMap::toRaw(ClockId clock, const std::string &id, Ns referenceTime) const {
    const auto &s = lookup(clock, id);
    Ns base = subtractNs(referenceTime, fixed(s)), raw = base;
    // A fast clock can skip an integer timestamp, a slow one can map two to the same tick.
    for (int i = 0; i < 16; i++) {
        Ns next = subtractNs(base, drift(s, raw));
        if (next == raw)
            break;
        raw = next;
    }
    require(supports(s, raw) && subtractNs(base, drift(s, raw)) == raw, "no exact inverse timestamp");
    if (s.driftPpb < 0) {
        auto same = [&](Ns n) { return supports(s, n) && subtractNs(base, drift(s, n)) == n; };
        require((raw == lo || !same(raw - 1)) && (raw == hi || !same(raw + 1)),
                "ambiguous inverse timestamp");
    }
    return raw;
}
size_t SegmentTracker::observe(std::optional<Ns> stamp, std::optional<Ns> triggerId, bool restart) {
    if (restart || (stamp && lastStamp && *stamp < *lastStamp) ||
        (triggerId && lastTrigger && *triggerId < *lastTrigger)) {
        ++index;
        lastStamp.reset();
        lastTrigger.reset();
    }
    if (stamp)
        lastStamp = stamp;
    if (triggerId)
        lastTrigger = triggerId;
    return index;
}
} // namespace studio
