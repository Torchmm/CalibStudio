#include "TransformService.hpp"
#include "core/FrameGraph.hpp"
#include "time/ClockMap.hpp"
namespace studio {
namespace {
using namespace mono;
void require(bool ok, const char *reason) {
    if (!ok)
        throw std::invalid_argument(reason);
}
void checkKeys(const J &obj, std::set<string> allowed) {
    require(obj.is_object(), "expected object");
    for (auto &entry : obj.items())
        if (!allowed.count(entry.key()))
            throw std::invalid_argument("unexpected field: " + entry.key());
}
double number(const J &v) {
    require(v.is_number() && std::isfinite(v.get<double>()), "invalid scalar");
    return v.get<double>();
}
Eigen::Vector3d vector3(const J &v) {
    require(v.is_array() && v.size() == 3, "expected xyz");
    return {number(v.at(0)), number(v.at(1)), number(v.at(2))};
}
J xyz(Eigen::Vector3d v) {
    return {v.x(), v.y(), v.z()};
}
SE3d decode(const J &row) {
    checkKeys(row, {"to", "from_id", "matrix", "xyzw", "translation", "unit"});
    FrameId to(row.at("to").get<string>()), from(row.at("from_id").get<string>());
    auto scale = lengthScale(row.at("unit"));
    if (row.contains("matrix")) {
        require(!row.contains("xyzw") && !row.contains("translation"), "choose one transform representation");
        auto &m = row.at("matrix");
        require(m.is_array() && m.size() == 4, "expected 4x4 matrix");
        Eigen::Matrix4d matrix;
        for (int i = 0; i < 4; i++) {
            require(m.at(i).is_array() && m.at(i).size() == 4, "expected 4x4 matrix");
            for (int j = 0; j < 4; j++)
                matrix(i, j) = number(m.at(i).at(j));
        }
        matrix.topRightCorner<3, 1>() *= scale;
        return SE3d::fromMatrix(to, from, matrix);
    }
    auto &q = row.at("xyzw");
    require(q.is_array() && q.size() == 4, "expected xyzw quaternion");
    return {to, from, Eigen::Quaterniond(number(q[3]), number(q[0]), number(q[1]), number(q[2])),
            vector3(row.at("translation")) * scale};
}
J encode(const SE3d &pose) {
    J matrix = J::array();
    auto m = pose.matrix();
    for (int i = 0; i < 4; i++)
        matrix.push_back({m(i, 0), m(i, 1), m(i, 2), m(i, 3)});
    auto &q = pose.rotation();
    return {{"to", pose.to().name},
            {"from_id", pose.from().name},
            {"matrix", matrix},
            {"unit", "m"},
            {"xyzw", {q.x(), q.y(), q.z(), q.w()}},
            {"translation", xyz(pose.translation())}};
}
Ns ns(const J &value) {
    return parseTime(value.get<string>());
}
std::optional<Ns> field(const J &obj, const char *key) {
    if (!obj.contains(key) || obj.at(key).is_null())
        return {};
    return ns(obj.at(key));
}
Segment segment(const J &r) {
    checkKeys(r, {"clock", "segment", "source", "anchor_ns", "epoch_offset_ns", "driver_ns", "residual_ns",
                  "uncertainty_ns", "first_ns", "last_ns", "drift_ppm", "drift_verified"});
    Segment s;
    s.clock = {r.at("clock").get<string>()};
    s.id = r.at("segment");
    s.source = r.at("source");
    s.anchor = ns(r.at("anchor_ns"));
    s.epochOffset = ns(r.value("epoch_offset_ns", J("0")));
    s.driverOffset = ns(r.value("driver_ns", J("0")));
    s.residual = ns(r.at("residual_ns"));
    s.uncertainty = ns(r.at("uncertainty_ns"));
    s.first = field(r, "first_ns");
    s.last = field(r, "last_ns");
    double ppb = number(r.value("drift_ppm", J(0))) * 1000;
    require(std::abs(ppb) <= 1e7 && std::abs(ppb - std::round(ppb)) < 1e-7, "drift resolution is 0.001 ppm");
    s.driftPpb = int(std::round(ppb));
    s.driftVerified = r.value("drift_verified", false);
    return s;
}
J convert(const ClockMap &map, const J &r) {
    checkKeys(r, {"clock", "segment", "raw_ns", "driver_stamp_ns", "host_ns", "trigger_ns", "meaning",
                  "exposure_ns", "midpoint_applied", "compensated", "target_clock", "target_segment"});
    Stamp t;
    t.clock = {r.at("clock").get<string>()};
    t.segment = r.at("segment");
    t.raw = field(r, "raw_ns");
    t.trigger = field(r, "trigger_ns");
    t.driver = field(r, "driver_stamp_ns");
    t.host = field(r, "host_ns");
    t.exposure = field(r, "exposure_ns");
    t.compensated = r.value("compensated", false);
    t.midpointApplied = r.value("midpoint_applied", false);
    static const std::map<string, TimeMeaning> meanings = {{"instant", TimeMeaning::Instant},
                                                           {"start", TimeMeaning::ExposureStart},
                                                           {"end", TimeMeaning::ExposureEnd},
                                                           {"mid", TimeMeaning::ExposureMid}};
    auto meaning = r.value("meaning", "instant");
    require(meanings.count(meaning), "unknown or non-acquisition time meaning");
    t.meaning = meanings.at(meaning);
    auto result = map.map(t);
    J out = {{"input", r},
             {"reference_ns", std::to_string(result.reference)},
             {"total_ns", std::to_string(result.total)},
             {"downstream_ns", std::to_string(result.downstream)},
             {"midpoint_ns", std::to_string(result.midpoint)},
             {"drift_ns", std::to_string(result.drift)},
             {"compensated", true}};
    if (r.contains("target_clock") || r.contains("target_segment"))
        out["target_ns"] = std::to_string(
            map.toRaw({r.at("target_clock").get<string>()}, r.at("target_segment"), result.reference));
    return out;
}
} // namespace
mono::J deriveTransforms(const mono::J &config) {
    using namespace mono;
    checkKeys(config, {"schema_version", "reference_frame", "transforms", "points", "clock_ref", "clocks",
                       "samples", "point_times"});
    require(config.at("schema_version") == 2, "expected schema_version 2");
    auto out = J{{"schema_version", 2},    {"mode", "derived"},     {"frames", J::object()},
                 {"points_m", J::array()}, {"samples", J::array()}, {"point_times_ns", J::array()}};
    J empty = J::array();
    auto array = [&](const char *name) -> const J & {
        if (!config.contains(name))
            return empty;
        const auto &x = config.at(name);
        require(x.is_array(), "expected list");
        return x;
    };
    if (config.contains("transforms") || config.contains("points")) {
        FrameGraph graph;
        for (auto &row : array("transforms"))
            graph.add(decode(row));
        auto poses = graph.relativeTo(FrameId(config.at("reference_frame").get<string>()));
        for (auto &[frame, pose] : poses)
            out["frames"][frame.name] = encode(pose);
        for (auto &point : array("points")) {
            checkKeys(point, {"frame", "xyz_m"});
            auto &pose = poses.at(FrameId(point.at("frame").get<string>()));
            out["points_m"].push_back(xyz(pose.apply(vector3(point.at("xyz_m")))));
        }
    }
    if (config.contains("samples") || config.contains("clocks")) {
        ClockMap map({config.at("clock_ref").get<string>()});
        out["clock_ref"] = config.at("clock_ref");
        out["clocks"] = array("clocks");
        for (auto &r : array("clocks"))
            map.add(segment(r));
        for (auto &r : array("samples"))
            out["samples"].push_back(convert(map, r));
    }
    for (auto &p : array("point_times")) {
        checkKeys(p, {"scan_ns", "offset_ns"});
        out["point_times_ns"].push_back(std::to_string(addNs(ns(p.at("scan_ns")), ns(p.at("offset_ns")))));
    }
    require(!out["frames"].empty() || !out["samples"].empty() || !out["point_times_ns"].empty(),
            "nothing to derive");
    return out;
}
} // namespace studio
