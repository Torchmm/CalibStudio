#include "Coach.hpp"
#include "streams/ImageSource.hpp"
#include "li/ScanOdometry.hpp"
#include "io/PublishDirectory.hpp"
#include "core/CalibrationService.hpp"
#include <iomanip>
namespace studio::capture {
using rig::require;
namespace {
struct Sink {
    fs::path folder;
    std::ofstream timing, imu, events;
    J scans = J::array();
    int count = 0;
};
} // namespace
J readDataset(const fs::path &dir, Job &job) {
    auto base = fs::canonical(dir);
    auto raw = bytes(base / "dataset.json");
    require(digest(raw) == bytes(base / "dataset.sha256"), "dataset manifest changed");
    auto report = J::parse(raw);
    require(report.at("task") == "capture_dataset", "not a recorded dataset");
    for (auto &[name, sha] : report.at("files").items()) {
        auto path = fs::u8path(name);
        require(!path.has_root_path() && !path.empty(), "unexpected dataset path");
        for (auto &p : path)
            require(p != ".." && p != ".", "invalid dataset path");
        require(fs::canonical(base / path) == base / path && hashFile(base / path, job) == sha,
                "dataset file changed");
    }
    return report;
}
J materialize(const fs::path &dir, const fs::path &dest, Job &job) {
    require(!fs::exists(dest) && !dest.filename().empty(), "choose a new dataset directory");
    auto spec = J::parse(bytes(dir / "session.json"));
    auto cfg = spec.value("coach", J::object());
    int interval = cfg.value("interval", 1);
    require(interval > 0 && interval <= 1000, "invalid analysis stride");
    Coach coach(spec);
    std::map<string, J> sources;
    std::map<string, int> indices;
    std::map<std::pair<string, int>, Sink> files;
    auto tmp = dest;
    tmp += ".tmp-" + std::to_string(cv::getTickCount());
    require(fs::create_directories(tmp), "cannot stage dataset");
    try {
        for (auto &c : spec.at("channels"))
            sources.emplace(c.at("id").get<string>(), c);
        auto record = inspect(dir, job, [&](const J &e, const string &raw) {
            if (!e.contains("id"))
                return;
            string name = e.at("id");
            auto &source = sources.at(name);
            string type = e.at("event"), kind = source.at("kind");
            if (type == "mark") {
                coach.mark(name, e.at("sample"));
                return;
            }
            if (type == "drop" || type == "disconnect" || e.contains("gap_ns"))
                coach.gap(name);
            if (type != "sample")
                return;
            int i = indices[name]++, seg = e.at("segment");
            auto &s = files[{name, seg}];
            if (s.folder.empty()) {
                s.folder = tmp / ("segment-" + std::to_string(seg)) / name;
                require(fs::create_directories(s.folder), "duplicate dataset channel");
                s.timing.open(s.folder / "timing.csv", std::ios::binary);
                s.timing << "sequence,stamp_ns,header_ns,record_ns,source,path\n";
                s.events.open(s.folder / "events.ndjson", std::ios::binary);
                if (kind == "imu") {
                    s.imu.open(s.folder / "imu.csv", std::ios::binary);
                    s.imu << "stamp_ns,gx,gy,gz,ax,ay,az\n";
                }
            }
            auto stamp = e.at("stamp_ns").get<Ns>(), host = e.at("host_ns").get<Ns>();
            if (source.at("source") == "replay" && e.contains("record_ns"))
                host = e.at("record_ns");
            bool header = e.at("clock_source") == "device";
            string path;
            if (kind == "image") {
                path = std::to_string(s.count) + ".png";
                writeFile(s.folder / path, raw);
                if (i % interval == 0 && cfg.contains("target")) {
                    auto frame = cv::imdecode(cv::Mat(1, int(raw.size()), CV_8U, (void *)raw.data()),
                                              cv::IMREAD_UNCHANGED);
                    require(!frame.empty(), "invalid camera sample");
                    coach.image(name, i, seg, stamp, frame,
                                e.value("auto_select", cfg.value("automatic", true)), header);
                }
            } else if (kind == "imu") {
                path = "imu.csv";
                s.imu << stamp;
                auto &axes = e.at("axes");
                for (auto &x : axes)
                    s.imu << ',' << std::setprecision(17) << x.get<double>();
                s.imu << '\n';
                V w(axes[0].get<double>(), axes[1].get<double>(), axes[2].get<double>());
                if (source.value("gyro_unit", "rad/s") == "deg/s")
                    w *= CV_PI / 180.;
                coach.inertial(name, w);
            } else {
                auto scan = e.at("scan");
                path = std::to_string(s.count) + (scan.at("format") == "livox" ? ".json" : ".bin");
                writeFile(s.folder / path, raw);
                scan["id"] = std::to_string(s.count);
                scan["path"] = path;
                if (!header)
                    scan["state"] = "unknown";
                s.scans.push_back(scan);
                if (i % interval == 0)
                    decodeCloud(scan, s.folder / path, job, [&](ScanInput &&sample) {
                        vector<V> pts;
                        for (auto &p : sample.points)
                            pts.push_back(p.xyz);
                        coach.geometry(name, pts);
                    });
            }
            s.timing << s.count << ',' << stamp << ',' << (header ? std::to_string(stamp) : "") << ',' << host
                     << ',' << (header ? "header" : "record") << ',' << path << '\n';
            s.events << e.dump() << '\n';
            s.count++;
        });
        require(record.at("session_sha256") == digest(bytes(dir / "session.json")), "session changed");
        J streams = J::array(), digests = J::object();
        for (auto &[key, s] : files) {
            s.timing.close();
            s.events.close();
            require(s.timing.good() && s.events.good(), "cannot finalize channel index");
            auto &c = sources.at(key.first);
            if (s.imu.is_open()) {
                s.imu.close();
                require(s.imu.good(), "cannot finalize IMU CSV");
                J mapping = {{"id", key.first},
                             {"path", "imu.csv"},
                             {"clock", c.value("clock", "")},
                             {"gyro_unit", c.value("gyro_unit", "rad/s")},
                             {"accel_unit", c.value("accel_unit", "m/s2")}};
                writeFile(s.folder / "request.json", J{{"channels", J::array({mapping})}}.dump());
            }
            if (!s.scans.empty())
                writeFile(s.folder / "scans.json", J{{"scans", s.scans}}.dump());
            streams.push_back({{"id", key.first},
                               {"segment", key.second},
                               {"path", s.folder.lexically_relative(tmp).generic_u8string()},
                               {"kind", c.at("kind")},
                               {"samples", s.count}});
        }
        J replay = J::object();
        for (auto &s : streams) {
            auto k = std::to_string(s.at("segment").get<int>());
            if (!replay.contains(k))
                replay[k] = {
                    {"task", spec.at("task")}, {"session", spec.at("session")}, {"channels", J::array()}};
            auto c = sources.at(s.at("id").get<string>());
            c["source"] = "replay";
            c["path"] = s.at("path");
            replay[k]["channels"].push_back(c);
        }
        for (auto &[k, v] : replay.items())
            writeFile(tmp / ("replay-" + k + ".json"), v.dump(2));
        for (auto &f : fs::recursive_directory_iterator(tmp))
            if (f.is_regular_file())
                digests[f.path().lexically_relative(tmp).generic_u8string()] = hashFile(f.path(), job);
        J result = {{"task", "capture_dataset"},
                    {"schema_version", 2},
                    {"verified", false},
                    {"origin", record.at("origin")},
                    {"samples", record.at("samples")},
                    {"streams", streams},
                    {"capture_sha256", digest(record.dump())},
                    {"coach", coach.summary()},
                    {"files", digests}};
        auto body = result.dump();
        writeFile(tmp / "dataset.json", body);
        writeFile(tmp / "dataset.sha256", digest(body));
        require(readDataset(tmp, job) == result, "dataset verification failed");
        publishDirectory(tmp, dest, job);
        return result;
    } catch (...) {
        files.clear();
        std::error_code ec;
        fs::remove_all(tmp, ec);
        throw;
    }
}
} // namespace studio::capture
