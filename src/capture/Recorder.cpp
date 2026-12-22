#include "Recorder.hpp"
#include "core/CalibrationService.hpp"
#include "rig/RigGeometry.hpp"
#include <chrono>
#include <regex>
#include <sstream>
namespace studio::capture {
using rig::require;
namespace {
constexpr size_t limit = 64 * 1024 * 1024;
J safeSpec(const J &cfg) {
    J result = {{"schema_version", 2},
                {"task", cfg.at("task")},
                {"session", cfg.at("session")},
                {"channels", J::array()},
                {"reserve_mb", cfg.value("reserve_mb", 256LL)}};
    require(!cfg.at("session").get<string>().empty() && cfg.at("channels").size() <= 64 &&
                cfg.at("channels").is_array() && !cfg.at("channels").empty(),
            "missing capture session or channels");
    auto mb = result.at("reserve_mb").get<long long>();
    require(mb > 0 && mb <= 1000000000, "invalid free space reserve");
    if (cfg.contains("coach"))
        result["coach"] = cfg.at("coach");
    std::set<string> names;
    std::regex safe("[A-Za-z][A-Za-z0-9_-]{0,63}");
    for (auto &c : cfg.at("channels")) {
        string id = c.at("id"), kind = c.at("kind"), origin = c.at("source");
        require(std::regex_match(id, safe) && names.insert(id).second, "invalid or duplicate stream name");
        require(kind == "image" || kind == "imu" || kind == "cloud", "unsupported stream type");
        require(origin == "usb" || origin == "rtsp" || origin == "ros1" || origin == "ros2" ||
                    origin == "replay",
                "unsupported device");
        require(c.value("expected_hz", 0.) >= 0 && c.value("expected_hz", 0.) < 1e6, "invalid expected rate");
        J row = J::object();
        for (auto key : {"id", "kind", "source", "device_id", "serial", "clock", "expected_hz", "topic",
                         "gyro_unit", "accel_unit", "time", "duration_ns", "state", "settings", "encoding"})
            if (c.contains(key))
                row[key] = c.at(key);
        result["channels"].push_back(row);
    }
    return result;
}
struct Channel {
    J spec, properties = J::object();
    int segments = 0;
    size_t count = 0, missing = 0, gaps = 0, headers = 0;
    bool split = true;
    std::optional<Ns> last, first, sequence;
};
struct Ledger {
    std::map<string, Channel> streams;
    size_t samples = 0, events = 0, dropped = 0;
    bool paused = false;
    J notices = J::array();
    explicit Ledger(const J &cfg) {
        for (auto &c : cfg.at("channels"))
            streams.emplace(c.at("id").get<string>(), Channel{c});
    }
    void notice(const J &e) {
        if (notices.size() < 256)
            notices.push_back(e);
    }
    void add(J &e, const string &payload) {
        string type = e.at("event");
        ++events;
        if (type == "pause" || type == "resume") {
            require(payload.empty() && paused == (type == "resume"), "invalid pause transition");
            paused = type == "pause";
            for (auto &[k, c] : streams)
                c.split = true;
            notice(e);
            return;
        }
        auto &c = streams.at(e.at("id").get<string>());
        if (type == "mark") {
            require(c.spec.at("kind") == "image" && payload.empty() && e.at("sample").get<size_t>() < c.count,
                    "invalid retained frame");
            notice(e);
            return;
        }
        if (type == "disconnect" || type == "open" || type == "drop") {
            require(payload.empty(), "control payload");
            if (type != "drop")
                c.split = true;
            if (type == "open")
                c.properties = e.value("properties", J::object());
            if (type == "drop")
                dropped += e.at("count").get<size_t>();
            notice(e);
            return;
        }
        require(type == "sample" && !paused && e.at("host_ns").is_number_integer(),
                "unexpected capture record");
        string kind = c.spec.at("kind");
        if (kind == "imu") {
            require(payload.empty() && e.at("axes").size() == 6, "expected six axes");
            for (auto &x : e.at("axes"))
                require(x.is_number() && std::isfinite(x.get<double>()), "invalid IMU sample");
        } else if (kind == "image") {
            require(payload.size() > 8 && payload.compare(0, 8, "\x89PNG\r\n\x1a\n", 8) == 0,
                    "expected lossless PNG");
        } else
            require(!payload.empty() && e.at("scan").is_object(), "missing laser scan");
        bool device =
            e.contains("device_ns") && e.at("device_ns").is_number_integer() && e.at("device_ns") > 0;
        if (c.spec.at("source") == "rtsp" || c.spec.at("source") == "usb")
            device = false;
        bool original = !device && c.spec.at("source") == "replay" && e.contains("record_ns");
        Ns stamp = e.at(device ? "device_ns" : original ? "record_ns" : "host_ns");
        std::optional<Ns> seq;
        if (e.contains("sequence") && e.at("sequence").is_number_integer())
            seq = e.at("sequence").get<Ns>();
        if (c.last && (stamp <= *c.last || (seq && c.sequence && *seq <= *c.sequence)))
            c.split = true;
        if (c.split) {
            c.last.reset();
            c.sequence.reset();
            c.segments++;
            c.split = false;
        }
        e["segment"] = c.segments;
        e["clock_source"] = device ? "device" : original ? "record" : "host_receive";
        e["stamp_ns"] = stamp;
        if (c.last) {
            auto dt = subtractNs(stamp, *c.last);
            double hz = c.spec.value("expected_hz", 0.);
            auto gap = seq && c.sequence ? subtractNs(*seq, *c.sequence) - 1 : 0;
            if (gap > 0 || dt * 1.e-9 * hz > 1.6) {
                ++c.gaps;
                c.missing += size_t(std::max<Ns>(0, gap));
                e["gap_ns"] = dt;
                e["sequence_missing"] = gap;
                notice({{"event", "gap"},
                        {"id", e.at("id")},
                        {"before_ns", *c.last},
                        {"after_ns", stamp},
                        {"missing", gap}});
            }
        }
        c.sequence = seq;
        c.last = stamp;
        if (!c.first)
            c.first = stamp;
        c.headers += device;
        c.count++;
        samples++;
    }
    J report() const {
        J summary = J::object();
        bool replay = false, live = false, complete = true;
        for (auto &[name, c] : streams) {
            bool recorded = c.spec.at("source") == "replay";
            replay |= recorded;
            live |= !recorded;
            complete &= c.count > 0;
            summary[name] = {{"segments", c.segments},
                             {"samples", c.count},
                             {"gaps", c.gaps},
                             {"missing", c.missing},
                             {"device_stamps", c.headers},
                             {"first_ns", c.first ? J(*c.first) : J(nullptr)},
                             {"last_ns", c.last ? J(*c.last) : J(nullptr)},
                             {"properties", c.properties},
                             {"time_certified", false}};
        }
        return {{"task", "capture"},       {"schema_version", 2},
                {"verified", false},       {"synchronized", false},
                {"events", events},        {"samples", samples},
                {"dropped", dropped},      {"origin", live ? (replay ? "mixed" : "live") : "replay"},
                {"all_present", complete}, {"channels", summary},
                {"notices", notices}};
    }
};
bool next(std::istream &in, J &e, string &payload) {
    string line;
    if (!std::getline(in, line))
        return false;
    require(line.size() <= 1024 * 1024, "oversized capture metadata");
    e = J::parse(line);
    auto n = e.at("size").get<size_t>();
    require(n <= limit, "oversized sample");
    payload.resize(n);
    if (n)
        require(bool(in.read(payload.data(), n)), "truncated capture sample");
    return true;
}
J scan(const fs::path &dir, Job &job, Visitor visitor, bool partial) {
    auto spec = bytes(dir / "session.json");
    Ledger ledger(safeSpec(J::parse(spec)));
    std::ifstream journal(dir / "blocks.ndjson", std::ios::binary);
    require(bool(journal), "missing journal");
    string line;
    size_t index = 0;
    while (std::getline(journal, line)) {
        if (partial && journal.eof())
            break;
        job.check();
        auto block = J::parse(line);
        require(block.at("index") == index, "block sequence changed");
        auto file = dir / (std::to_string(index++) + ".block");
        require(!fs::is_symlink(file) && fs::file_size(file) < limit + 16 * 1024 * 1024,
                "invalid capture block");
        auto raw = bytes(file);
        require(block.at("sha256") == digest(raw), "capture block changed");
        std::istringstream stream(raw);
        J e;
        string data;
        auto prev = ledger.events;
        while (next(stream, e, data)) {
            auto original = e;
            ledger.add(e, data);
            require(e == original, "timing provenance mismatch");
            if (visitor)
                visitor(e, data);
        }
        require(ledger.events - prev == block.at("events"), "capture event count mismatch");
    }
    auto r = ledger.report();
    r["blocks"] = index;
    r["session_sha256"] = digest(spec);
    r["journal_sha256"] = digest(bytes(dir / "blocks.ndjson"));
    return r;
}
J seal(const fs::path &dir, bool recovered, Job &job) {
    auto report = scan(dir, job, {}, false);
    require(report.at("samples") > 0, "empty recording");
    report["recovered"] = recovered;
    auto data = report.dump();
    writeFile(dir / "capture.tmp", data);
    writeFile(dir / "capture.sha256", digest(data));
    fs::rename(dir / "capture.tmp", dir / "capture.json");
    return report;
}
} // namespace
J record(const J &config, const fs::path &dir, std::istream &in, Job &job) {
    auto cfg = safeSpec(config);
    Ledger ledger(cfg);
    require(!dir.filename().empty() && fs::create_directories(dir), "new recording directory required");
    writeFile(dir / "session.json", cfg.dump());
    std::ofstream journal(dir / "blocks.ndjson", std::ios::binary);
    require(bool(journal), "cannot create capture journal");
    size_t index = 0, count = 0;
    string buffer;
    auto reserve = uintmax_t(cfg.at("reserve_mb").get<long long>()) * 1024 * 1024;
    auto last = std::chrono::steady_clock::now();
    auto flush = [&] {
        if (buffer.empty())
            return;
        auto space = fs::space(dir).available;
        require(space > reserve + buffer.size(), "insufficient disk space; incomplete capture");
        if (space < reserve * 2 + buffer.size())
            std::cerr << "low disk space\n";
        auto name = std::to_string(index);
        writeFile(dir / (name + ".partial"), buffer);
        fs::rename(dir / (name + ".partial"), dir / (name + ".block"));
        journal << J{{"index", index++}, {"events", count}, {"sha256", digest(buffer)}}.dump() << '\n';
        journal.flush();
        require(bool(journal), "cannot flush recording journal");
        count = 0;
        buffer.clear();
        last = std::chrono::steady_clock::now();
    };
    J event;
    string raw;
    while (true) {
        job.check();
        if (!next(in, event, raw)) {
            flush();
            throw std::invalid_argument("stream interrupted; recover completed blocks");
        }
        if (event.at("event") == "end") {
            require(raw.empty(), "invalid end marker");
            break;
        }
        ledger.add(event, raw);
        buffer += event.dump();
        buffer += '\n';
        buffer += raw;
        ++count;
        if (count >= 256 || buffer.size() >= 8 * 1024 * 1024 || event.at("event") != "sample" ||
            std::chrono::steady_clock::now() - last > std::chrono::seconds(1))
            flush();
    }
    flush();
    journal.close();
    return seal(dir, false, job);
}
J inspect(const fs::path &dir, Job &job, Visitor visitor) {
    auto data = bytes(dir / "capture.json");
    require(digest(data) == bytes(dir / "capture.sha256"), "capture index damaged");
    auto saved = J::parse(data);
    auto report = scan(dir, job, visitor, false);
    report["recovered"] = saved.at("recovered");
    require(saved == report, "capture readback mismatch");
    return report;
}
J recover(const fs::path &dir, const fs::path &out, Job &job) {
    require(!fs::exists(dir / "capture.json") && !fs::exists(out),
            "recover only interrupted captures into new directory");
    auto d = scan(dir, job, {}, true);
    require(d.at("samples") > 0 && fs::create_directories(out), "no complete capture blocks");
    auto spec = bytes(dir / "session.json");
    writeFile(out / "session.json", spec);
    std::ifstream src(dir / "blocks.ndjson", std::ios::binary);
    std::ofstream journal(out / "blocks.ndjson", std::ios::binary);
    for (size_t i = 0; i < d.at("blocks").get<size_t>(); i++) {
        job.check();
        string line;
        require(bool(std::getline(src, line)), "missing journal record");
        auto name = std::to_string(i) + ".block";
        fs::copy_file(dir / name, out / name);
        journal << line << '\n';
    }
    journal.close();
    return seal(out, true, job);
}
} // namespace studio::capture
