#include "BridgeReader.hpp"
#include "ImageSource.hpp"
#include "PcdReader.hpp"
#include "CsvReader.hpp"
#include <regex>
namespace studio {
using namespace mono;
namespace {
void check(bool ok, string reason) {
    if (!ok)
        throw std::invalid_argument(reason);
}
} // namespace
J verifyBridge(const fs::path &dir, Job &job) {
    auto base = fs::canonical(dir);
    job.check();
    auto doc = J::parse(bytes(base / "bridge.json"));
    check(doc.at("schema_version") == 2 && doc.at("task") == "ros_import" &&
              (doc.at("ros") == 1 || doc.at("ros") == 2),
          "unsupported bridge manifest");
    auto &channels = doc.at("channels");
    auto &files = doc.at("files");
    check(channels.is_array() && !channels.empty() && files.is_object(), "missing bridge channels");
    const std::regex safe("[a-zA-Z][a-zA-Z0-9_-]{0,63}"), file("[a-zA-Z0-9_-]+[.][a-zA-Z0-9]+");
    std::set<string> ids, seen;
    size_t total = 0;
    for (auto &c : channels) {
        auto id = c.at("id").get<string>(), kind = c.at("kind").get<string>();
        check(std::regex_match(id, safe) && ids.insert(id).second, "invalid sensor identifier");
        job.check("核验 " + id);
        auto folder = base / fs::u8path(id);
        check(fs::canonical(folder) == folder, "linked channel folder");
        auto verify = [&](string name) {
            check(std::regex_match(name, file), "unexpected file path");
            auto key = id + "/" + name;
            auto path = folder / fs::u8path(name);
            if (seen.insert(key).second)
                check(files.contains(key) && fs::canonical(path) == path &&
                          hashFile(path, job) == files.at(key),
                      "unverified data file " + key);
            return path;
        };
        std::ifstream timing(verify("timing.csv"));
        string line;
        check(bool(std::getline(timing, line)), "empty time table");
        if (!line.empty() && line.back() == '\r')
            line.pop_back();
        check(line == "sequence,stamp_ns,header_ns,record_ns,source,path", "unexpected timing schema");
        ImuChannel imu;
        J scans;
        bool cloud = kind == "PointCloud2" || kind == "Livox";
        if (kind == "Imu") {
            auto request = J::parse(bytes(verify("request.json")));
            auto &s = request.at("channels").at(0);
            check(s.at("path") == "imu.csv" && s.at("id") == id && s.at("gyro_unit") == "rad/s" &&
                      s.at("accel_unit") == "m/s2",
                  "IMU mapping mismatch");
            verify("imu.csv");
            imu = readCsv(s, folder, job);
            check(imu.acceleration && !imu.paired && imu.rows.size() == c.at("samples"),
                  "IMU count mismatch");
        } else if (cloud) {
            scans = J::parse(bytes(verify("scans.json"))).at("scans");
            check(scans.is_array() && scans.size() == c.at("samples"), "scan count mismatch");
        } else
            check(kind == "Image" || kind == "CompressedImage", "unsupported bridge type");
        size_t index = 0, fallback = 0;
        Ns first = 0, last = 0;
        while (std::getline(timing, line)) {
            if (!line.empty() && line.back() == '\r')
                line.pop_back();
            if (index % 1024 == 0)
                job.check();
            auto row = csvRow(line);
            check(row.size() == 6 && row[0] == std::to_string(index) && index < c.at("samples").get<size_t>(),
                  "invalid sequence");
            Ns stamp = parseTime(row[1]), record = parseTime(row[3]);
            check(stamp >= 0 && record >= 0, "invalid bag timestamp");
            if (row[4] == "header")
                check(stamp > 0 && stamp == parseTime(row[2]), "sensor time mismatch");
            else {
                check(row[4] == "record" && stamp == record && (row[2].empty() || parseTime(row[2]) == 0),
                      "incorrect record fallback");
                ++fallback;
            }
            if (!index)
                first = stamp;
            last = stamp;
            if (kind == "Imu")
                check(row[5] == "imu.csv" && imu.rows.at(index).time == stamp, "IMU time mismatch");
            else {
                auto path = verify(row[5]);
                if (cloud) {
                    auto &spec = scans.at(index);
                    check(spec.at("path") == row[5] &&
                              spec.at("format") == (kind == "Livox" ? "livox" : "pointcloud2"),
                          "scan mapping mismatch");
                    if (kind == "PointCloud2") {
                        if (row[4] == "header")
                            check(spec.at("stamp_ns") == stamp, "cloud stamp mismatch");
                        else
                            check(!spec.contains("stamp_ns") && spec.at("state") == "unknown",
                                  "unsupported point time fallback");
                    }
                    decodeCloud(spec, path, job,
                                [&](ScanInput &&scan) { check(!scan.points.empty(), "empty scan"); });
                } else {
                    auto raw = bytes(path);
                    check(!raw.empty() && !cv::imdecode(cv::Mat(1, int(raw.size()), CV_8U, raw.data()),
                                                        cv::IMREAD_UNCHANGED)
                                               .empty(),
                          "image readback failed");
                }
            }
            ++index;
        }
        check(timing.eof() && index && index == c.at("count") && index == c.at("samples") &&
                  first == c.at("first_ns") && last == c.at("last_ns") &&
                  fallback == c.at("record_fallbacks"),
              "topic count or timestamp mismatch");
        total += index;
    }
    check(seen.size() == files.size(), "unreferenced bridge file");
    return {{"task", "bridge_read"}, {"verified", true},     {"ros", doc.at("ros")},
            {"messages", total},     {"channels", channels}, {"skipped", doc.at("skipped")}};
}
} // namespace studio
