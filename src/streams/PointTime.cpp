#include "PcdReader.hpp"
#include "ImageSource.hpp"
#include "io/PublishDirectory.hpp"
#include <cmath>
namespace studio {
using namespace mono;
namespace {
constexpr size_t blockSize = 16384;
void check(bool ok, string why) {
    if (!ok)
        throw std::invalid_argument(why);
}
template <class T> J opt(const std::optional<T> &v) {
    return v ? J(*v) : J(nullptr);
}
J xyz(const V &v) {
    return J::array({v[0], v[1], v[2]});
}
string fileName(size_t scan, size_t block) {
    return std::to_string(scan) + "-" + std::to_string(block) + ".cbor";
}
J compact(const CloudPoint &p) {
    return J::array({p.index, p.xyz[0], p.xyz[1], p.xyz[2], opt(p.intensity), opt(p.ring), opt(p.tag),
                     opt(p.raw), opt(p.time)});
}
void writeBlock(const fs::path &dir, J &info, J &rows, size_t scan) {
    auto raw = J::to_cbor(rows);
    string buf(raw.begin(), raw.end());
    auto name = fileName(scan, info.at("blocks").size());
    writeFile(dir / name, buf);
    info["blocks"].push_back({{"file", name}, {"count", rows.size()}, {"sha256", digest(buf)}});
    rows.clear();
}
struct History {
    std::optional<Ns> stamp, latest;
    std::set<string> ids;
};
J storeScan(const J &spec, ScanInput &input, const fs::path &folder, size_t scan, History &history,
            Job &job) {
    check(history.ids.insert(input.id).second, "duplicate scan id or non-contiguous scan table");
    auto state = spec.value("state", "unknown");
    check(state == "unknown" || state == "raw" || state == "compensated", "unknown processing state");
    string ref = "unknown";
    int sign = 1;
    if (spec.contains("time")) {
        auto &time = spec.at("time");
        ref = time.at("reference").get<string>();
        sign = time.at("sign").get<int>();
        check((ref == "start" || ref == "end" || ref == "absolute") && (sign == 1 || sign == -1) &&
                  (ref != "absolute" || sign == 1),
              "invalid point time convention");
        if (spec.at("format") == "livox")
            check(ref == "start" && sign == 1, "Livox timebase is start of scan");
    }
    std::optional<Ns> duration;
    if (spec.contains("duration_ns")) {
        duration = parseTime(spec.at("duration_ns").dump());
        check(*duration > 0, "duration must be positive");
    }
    std::set<string> reasons;
    if (state != "raw")
        reasons.insert("raw_state_unverified");
    if (ref == "unknown")
        reasons.insert("time_unknown");
    if (!duration)
        reasons.insert("duration_unknown");
    if (!input.stamp)
        reasons.insert("scan_stamp_unknown");
    if (input.stamp && history.stamp) {
        auto delta = subtractNs(*input.stamp, *history.stamp);
        if (delta <= 0)
            reasons.insert("scan_clock_reversal");
        else if (duration && std::abs(double(delta) / *duration - 1.) > .2)
            reasons.insert("scan_frequency_mismatch");
    }
    J record = {{"id", input.id},
                {"stamp_ns", opt(input.stamp)},
                {"duration_ns", opt(duration)},
                {"state", state},
                {"reference", ref},
                {"sign", sign},
                {"blocks", J::array()}};
    double scale = spec.value("xyz_scale", 1.);
    check(std::isfinite(scale) && scale > 0, "positive xyz_scale required");
    size_t valid = 0, timed = 0, backwards = 0;
    std::optional<Ns> first, last, prev;
    J rows = J::array();
    V low{}, high{};
    for (auto &p : input.points) {
        if (p.index % 4096 == 0)
            job.check();
        p.xyz *= scale;
        if (!std::isfinite(p.xyz[0]) || !std::isfinite(p.xyz[1]) || !std::isfinite(p.xyz[2]))
            continue;
        if (!valid)
            low = high = p.xyz;
        for (int k = 0; k < 3; ++k) {
            low[k] = std::min(low[k], p.xyz[k]);
            high[k] = std::max(high[k], p.xyz[k]);
        }
        ++valid;
        if (p.raw) {
            if (ref == "absolute")
                p.time = p.raw;
            else if (input.stamp)
                p.time = sign > 0 ? addNs(*input.stamp, *p.raw) : subtractNs(*input.stamp, *p.raw);
        }
        if (p.time) {
            ++timed;
            auto t = *p.time;
            if (input.stamp && duration) {
                auto dt = subtractNs(t, *input.stamp);
                if (ref == "end" ? (dt > 0 || dt < -*duration) : (dt < 0 || dt > *duration))
                    reasons.insert("time_outside_scan");
            }
            if (prev && t < *prev)
                ++backwards;
            prev = t;
            if (!first || t < *first)
                first = t;
            if (!last || t > *last)
                last = t;
        }
        rows.push_back(compact(p));
        if (rows.size() == blockSize)
            writeBlock(folder, record, rows, scan);
    }
    check(valid > 0, "no finite point");
    if (!rows.empty())
        writeBlock(folder, record, rows, scan);
    if (timed < valid)
        reasons.insert("missing_point_time");
    if (backwards)
        reasons.insert("point_order_or_wrap");
    if (first && last && duration && timed > 1 && double(subtractNs(*last, *first)) < .01 * *duration)
        reasons.insert("implausible_time_span");
    if (first && last && *first == *last && valid > 1)
        reasons.insert("constant_point_time");
    if (first && history.latest && *first < *history.latest)
        reasons.insert("overlapping_or_reversed_scans");
    history.latest = last;
    history.stamp = input.stamp;
    record.update(J{{"valid", valid},
                    {"invalid", input.points.size() - valid},
                    {"timed", timed},
                    {"time_fraction", double(timed) / valid},
                    {"min_m", xyz(low)},
                    {"max_m", xyz(high)},
                    {"first_ns", opt(first)},
                    {"last_ns", opt(last)},
                    {"backwards", backwards},
                    {"blocked_by", reasons},
                    {"dynamic_eligible", reasons.empty()}});
    return record;
}
} // namespace
J describePoint(const CloudPoint &p) {
    return {{"source_index", p.index}, {"xyz_m", xyz(p.xyz)}, {"intensity", opt(p.intensity)},
            {"ring", opt(p.ring)},     {"tag", opt(p.tag)},   {"raw_ns", opt(p.raw)},
            {"time_ns", opt(p.time)}};
}
J indexCloud(const J &config, const fs::path &base, const fs::path &target, Job &job) {
    auto &specs = config.at("scans");
    check(specs.is_array() && !specs.empty(), "scans required");
    auto dest = fs::absolute(target).lexically_normal();
    check(!dest.filename().empty() && !fs::exists(dest), "new cloud directory required");
    auto tmp = dest;
    tmp += ".tmp-" + std::to_string(cv::getTickCount());
    check(fs::create_directories(tmp), "cannot stage point index");
    J report = {{"task", "cloud_index"},    {"schema_version", 2}, {"unit", "m"},
                {"dynamic_eligible", true}, {"scans", J::array()}, {"sources", J::array()}};
    J request;
    History history;
    try {
        for (auto &s : specs) {
            job.check("读取 " + s.at("id").get<string>());
            auto path = fs::absolute(base / fs::u8path(s.at("path").get<string>())).lexically_normal();
            auto hash = hashFile(path, job);
            check(hash == s.value("sha256", hash), "source cloud fingerprint mismatch");
            J relocated = s;
            relocated["path"] = path.lexically_proximate(dest).generic_u8string();
            relocated["sha256"] = hash;
            request["scans"].push_back(relocated);
            decodeCloud(s, path, job, [&](ScanInput &&input) {
                auto record = storeScan(s, input, tmp, report["scans"].size(), history, job);
                record["source"] = report["sources"].size();
                if (!record.at("dynamic_eligible").get<bool>())
                    report["dynamic_eligible"] = false;
                report["scans"].push_back(std::move(record));
            });
            check(hashFile(path, job) == hash, "point source changed while indexing");
            report["sources"].push_back({{"sha256", hash}, {"spec", s}});
        }
        writeFile(tmp / "request.json", request.dump(2));
        auto json = report.dump(2);
        writeFile(tmp / "cloud.json", json);
        writeFile(tmp / "cloud.sha256", digest(json));
        auto saved = openCloud(tmp);
        check(saved == report, "cloud readback mismatch");
        for (size_t k = 0; k < saved["scans"].size(); ++k)
            cloudBlock(tmp, saved, k, 0, job);
        publishDirectory(tmp, dest, job);
        return report;
    } catch (...) {
        std::error_code ec;
        fs::remove_all(tmp, ec);
        throw;
    }
}
J openCloud(const fs::path &dir) {
    auto json = bytes(dir / "cloud.json");
    check(digest(json) == bytes(dir / "cloud.sha256"), "cloud index fingerprint mismatch");
    auto report = J::parse(json);
    check(report.at("schema_version") == 2 && report.at("task") == "cloud_index" &&
              report.at("scans").is_array() && !report.at("scans").empty(),
          "invalid point index");
    return report;
}
vector<CloudPoint> cloudBlock(const fs::path &dir, const J &report, size_t scan, size_t block, Job &job) {
    job.check();
    auto &meta = report.at("scans").at(scan).at("blocks").at(block);
    auto name = fileName(scan, block);
    check(name == meta.at("file") && fs::file_size(dir / name) <= blockSize * 128, "invalid block");
    auto raw = bytes(dir / name);
    check(digest(raw) == meta.at("sha256"), "point block fingerprint mismatch");
    auto rows = J::from_cbor(raw);
    check(rows.is_array() && rows.size() <= blockSize && rows.size() == meta.at("count"),
          "point count mismatch");
    vector<CloudPoint> points;
    points.reserve(rows.size());
    for (auto &r : rows) {
        CloudPoint p;
        p.index = r.at(0).get<size_t>();
        p.xyz = {r.at(1).get<double>(), r.at(2).get<double>(), r.at(3).get<double>()};
        if (!r.at(4).is_null())
            p.intensity = r.at(4).get<double>();
        if (!r.at(5).is_null())
            p.ring = r.at(5).get<unsigned>();
        if (!r.at(6).is_null())
            p.tag = r.at(6).get<unsigned>();
        if (!r.at(7).is_null())
            p.raw = r.at(7).get<Ns>();
        if (!r.at(8).is_null())
            p.time = r.at(8).get<Ns>();
        points.push_back(p);
    }
    return points;
}
} // namespace studio
