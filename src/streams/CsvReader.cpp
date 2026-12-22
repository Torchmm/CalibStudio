#include "CsvReader.hpp"
#include "ImageSource.hpp"
#include <charconv>
#include <cmath>
namespace studio {
using namespace mono;
namespace {
void check(bool ok, string why) {
    if (!ok)
        throw std::invalid_argument(std::move(why));
}
vector<string> split(const string &line, char sep) {
    vector<string> out;
    string field;
    bool quoted = false, closed = false;
    for (size_t i = 0; i < line.size(); ++i) {
        char c = line[i];
        if (quoted) {
            if (c != '"')
                field += c;
            else if (i + 1 < line.size() && line[i + 1] == '"') {
                field += '"';
                ++i;
            } else {
                quoted = false;
                closed = true;
            }
        } else if (c == sep) {
            out.push_back(std::move(field));
            field.clear();
            closed = false;
        } else if (c == '"') {
            check(!closed && field.empty(), "unexpected quote");
            quoted = true;
        } else {
            check(!closed, "data after closing quote");
            field += c;
        }
    }
    check(!quoted, "unterminated quote");
    out.push_back(std::move(field));
    for (auto &v : out) {
        auto first = v.find_first_not_of(" \t");
        if (first == string::npos)
            v.clear();
        else
            v = v.substr(first, v.find_last_not_of(" \t") - first + 1);
    }
    return out;
}
double number(const string &value) {
    double x = 0;
    auto p = value.data(), end = p + value.size();
    if (p != end && *p == '+')
        ++p;
    auto r = std::from_chars(p, end, x);
    check(r.ec == std::errc{} && r.ptr == end && std::isfinite(x), "expected finite numeric value");
    return x;
}
} // namespace
ImuChannel readCsv(const J &spec, const fs::path &base, Job &job) {
    const auto path = base / fs::u8path(spec.at("path").get<string>());
    auto id = spec.at("id").get<string>();
    check(!id.empty(), "channel id required");
    job.check("读取 " + id);
    std::ifstream input(path, std::ios::binary);
    check(input.good(), "cannot open CSV " + id);
    const string sep = spec.value("separator", ","), gu = spec.value("gyro_unit", "rad/s"),
                 au = spec.value("accel_unit", "m/s2");
    check(sep.size() == 1 && string(",;\t|").find(sep) != string::npos, "invalid separator");
    check((gu == "rad/s" || gu == "deg/s") && (au == "g" || au == "m/s2"), "invalid inertial unit");
    const double gs = gu == "deg/s" ? CV_PI / 180 : 1, as = au == "g" ? 9.80665 : 1;
    ImuChannel channel;
    channel.info = {{"id", id},
                    {"clock", spec.value("clock", "")},
                    {"sha256", hashFile(path, job)},
                    {"spec", spec},
                    {"gyro_scale", gs},
                    {"accel_scale", as}};
    channel.source = fs::absolute(path).lexically_normal();
    if (spec.contains("sha256"))
        check(spec.at("sha256") == channel.info.at("sha256"), "CSV fingerprint mismatch");
    auto positive = [&](string key) {
        if (!spec.contains(key))
            return 0.;
        double d = spec.at(key).get<double>();
        check(std::isfinite(d) && d > 0, key + " must be positive");
        return d;
    };
    channel.gyroLimit = positive("gyro_limit") * gs;
    channel.accelLimit = positive("accel_limit") * as;
    channel.expectedHz = positive("expected_hz");
    const bool header = spec.value("header", true);
    auto columns = spec.value("columns", J::object());
    check(columns.is_object(), "column map required");
    vector<string> names;
    string unit = spec.value("time_unit", "");
    string line;
    size_t lineNo = 0, width = 0;
    const vector<string> keys = {"stamp", "gx", "gy", "gz",          "ax",     "ay",     "az",
                                 "vx",    "vy", "vz", "temperature", "status", "host_ns"};
    for (auto it = columns.begin(); it != columns.end(); ++it)
        check(std::find(keys.begin(), keys.end(), it.key()) != keys.end(), "unknown column " + it.key());
    std::array<int, 13> map;
    map.fill(-1);
    while (std::getline(input, line)) {
        ++lineNo;
        if (lineNo % 2048 == 0)
            job.check();
        if (lineNo == 1 && line.rfind("\xef\xbb\xbf", 0) == 0)
            line.erase(0, 3);
        if (!line.empty() && line.back() == '\r')
            line.pop_back();
        if (line.empty())
            continue;
        try {
            auto fields = split(line, sep[0]);
            if (!width) {
                width = fields.size();
                if (header) {
                    names = fields;
                    check(std::set<string>(names.begin(), names.end()).size() == names.size(),
                          "duplicate column name");
                }
                std::set<int> used;
                for (size_t j = 0; j < keys.size(); ++j) {
                    const auto &key = keys[j];
                    int index = -1;
                    if (columns.contains(key) && columns.at(key).is_number_integer()) {
                        auto raw = columns.at(key).get<std::int64_t>();
                        check(raw >= 0 && size_t(raw) < width, "column outside row");
                        index = int(raw);
                    } else if (header) {
                        string name = columns.value(key, key);
                        if (j == 0 && !columns.contains(key)) {
                            bool ns = std::count(names.begin(), names.end(), "stamp_ns") != 0,
                                 ms = std::count(names.begin(), names.end(), "t_ms") != 0;
                            check(ns != ms, "map stamp column explicitly");
                            name = ns ? "stamp_ns" : "t_ms";
                        }
                        auto pos = std::find(names.begin(), names.end(), name);
                        if (pos != names.end())
                            index = int(pos - names.begin());
                    }
                    if (index < 0) {
                        check(j >= 4 && !columns.contains(key), "missing column " + key);
                        continue;
                    }
                    check(used.insert(index).second, "reused column " + key);
                    map[j] = index;
                    channel.info["mapping"][key] = index;
                }
                if (header) {
                    auto name = names[map[0]];
                    string hint = name == "stamp_ns" ? "ns" : name == "t_ms" ? "ms" : "";
                    if (unit.empty())
                        unit = hint;
                    check(hint.empty() || unit == hint, "timestamp unit conflicts with header");
                }
                check(!unit.empty(), "time_unit needed for custom stamp");
                parseTime("0", unit);
                auto axes = [&](int i) {
                    int n = (map[i] >= 0) + (map[i + 1] >= 0) + (map[i + 2] >= 0);
                    check(n == 0 || n == 3, "incomplete axis columns");
                    return n == 3;
                };
                channel.acceleration = axes(4);
                channel.paired = axes(7);
                check(!channel.accelLimit || channel.acceleration, "accel_limit without accelerometer");
                channel.info.update(J{{"time_unit", unit},
                                      {"header", names},
                                      {"accel_present", channel.acceleration},
                                      {"paired", channel.paired},
                                      {"six_axis", channel.acceleration && !channel.paired}});
                if (header)
                    continue;
            }
            check(fields.size() == width, "inconsistent column count");
            ImuRow row;
            row.line = lineNo;
            row.time = parseTime(fields[map[0]], unit);
            auto vectorAt = [&](int n, double scale) {
                V v;
                for (int j = 0; j < 3; ++j) {
                    v[j] = number(fields[map[n + j]]) * scale;
                    check(std::isfinite(v[j]), "unit conversion overflow");
                }
                return v;
            };
            row.gyro = vectorAt(1, gs);
            if (channel.acceleration)
                row.accel = vectorAt(4, as);
            if (channel.paired)
                row.visual = vectorAt(7, gs);
            if (map[10] >= 0 && !fields[map[10]].empty())
                row.temperature = number(fields[map[10]]);
            if (map[11] >= 0)
                row.status = fields[map[11]];
            if (map[12] >= 0 && !fields[map[12]].empty())
                row.host = parseTime(fields[map[12]]);
            channel.rows.push_back(std::move(row));
        } catch (const std::exception &e) {
            throw std::invalid_argument(id + " line " + std::to_string(lineNo) + ": " + e.what());
        }
    }
    check(input.eof() && !channel.rows.empty(), "empty or unreadable CSV " + id);
    check(hashFile(path, job) == channel.info.at("sha256"), "CSV changed while reading");
    return channel;
}
} // namespace studio
