#include "PcdReader.hpp"
#include <charconv>
#include <cmath>
#include <cstring>
#include <sstream>
namespace studio {
using namespace mono;
namespace {
void check(bool ok, string reason) {
    if (!ok)
        throw std::invalid_argument(reason);
}
constexpr size_t limit = 1024ull * 1024 * 1024;
size_t bounded(std::int64_t n) {
    check(n > 0 && n <= limit, "invalid field dimension");
    return size_t(n);
}
size_t product(size_t x, size_t y) {
    check(y && x <= limit / y, "cloud exceeds one-frame limit");
    return x * y;
}
using Buffer = vector<unsigned char>;
Buffer read(std::istream &in, size_t n) {
    check(n <= limit, "frame too large");
    auto start = in.tellg();
    in.seekg(0, std::ios::end);
    check(in.tellg() - start >= std::streamoff(n), "truncated point data");
    in.seekg(start);
    Buffer bytes(n);
    check(bool(in.read(reinterpret_cast<char *>(bytes.data()), n)), "short binary cloud");
    return bytes;
}
uint64_t bits(const unsigned char *p, size_t width, bool big = false) {
    uint64_t u = 0;
    for (size_t k = 0; k < width; ++k)
        u = (u << 8) | p[big ? k : width - 1 - k];
    return u;
}
Buffer decompress(std::istream &in, size_t size, Job &job) {
    auto sizes = read(in, 8);
    size_t packed = bits(sizes.data(), 4);
    check(size == bits(sizes.data() + 4, 4) && size <= limit && packed && size <= packed * 88,
          "invalid compressed sizes");
    auto src = read(in, packed);
    Buffer out;
    out.reserve(size);
    size_t i = 0, checks = 0;
    auto get = [&]() {
        check(i < packed, "truncated LZF control");
        return size_t(src[i++]);
    };
    while (i < packed) {
        if (++checks % 32768 == 0)
            job.check();
        auto ctrl = get();
        if (ctrl < 32) {
            size_t n = ctrl + 1;
            check(i + n <= packed && out.size() + n <= size, "invalid LZF literal");
            out.insert(out.end(), src.begin() + i, src.begin() + i + n);
            i += n;
        } else {
            size_t n = ctrl >> 5;
            if (n == 7)
                n += get();
            n += 2;
            size_t distance = ((ctrl & 31) << 8) + 1 + get();
            check(distance <= out.size() && out.size() + n <= size, "invalid LZF reference");
            for (size_t j = 0; j < n; ++j)
                out.push_back(out[out.size() - distance]);
        }
    }
    check(out.size() == size, "incorrect LZF payload length");
    return out;
}
vector<string> tokens(const string &line, bool csv = false) {
    vector<string> fields;
    std::istringstream s(line);
    string v;
    if (csv) {
        while (std::getline(s, v, ',')) {
            auto a = v.find_first_not_of(" \t\r");
            fields.push_back(a == string::npos ? "" : v.substr(a, v.find_last_not_of(" \t\r") - a + 1));
        }
        if (!line.empty() && line.back() == ',')
            fields.emplace_back();
    } else
        while (s >> v)
            fields.push_back(v);
    return fields;
}
double real(const string &s) {
    double v = 0;
    auto end = s.data() + s.size();
    auto r = std::from_chars(s.data(), end, v);
    check(r.ptr == end && r.ec == std::errc{}, "invalid numeric point field");
    return v;
}
struct Field {
    string name;
    char kind;
    size_t bytes, count, offset;
};
struct Reader {
    const J &spec;
    Job &job;
    const ScanConsumer &consume;
    string timeField, unit;
    ScanInput scan;
    size_t source = 0;
    Reader(const J &s, Job &j, const ScanConsumer &cb) : spec(s), job(j), consume(cb) {
        scan.id = s.at("id").get<string>();
        check(!scan.id.empty(), "missing scan id");
        if (s.contains("stamp_ns"))
            scan.stamp = parseTime(s.at("stamp_ns").dump());
        if (s.contains("time")) {
            auto &t = s.at("time");
            timeField = t.at("field").get<string>();
            unit = t.at("unit").get<string>();
            check(
                !timeField.empty() &&
                    !std::set<string>{"x", "y", "z", "intensity", "ring", "tag", "scan_id", "scan_ns"}.count(
                        timeField),
                "missing or conflicting point time field");
            parseTime("0", unit);
        }
    }
    void push(CloudPoint p) {
        if (source % 4096 == 0)
            job.check();
        p.index = source++;
        check(scan.points.size() < 10000000, "split large scans before import");
        scan.points.push_back(std::move(p));
    }
    void finish() {
        check(!scan.points.empty(), "empty point cloud");
        consume(std::move(scan));
        scan = {};
    }
    void set(CloudPoint &p, const string &key, double v) {
        if (key == "x")
            p.xyz[0] = v;
        else if (key == "y")
            p.xyz[1] = v;
        else if (key == "z")
            p.xyz[2] = v;
        else if (key == "intensity" && std::isfinite(v))
            p.intensity = v;
        else if (key == "ring" || key == "tag") {
            check(std::isfinite(v) && v >= 0 && v <= 4294967295. && v == std::floor(v), "invalid ring/tag");
            (key == "ring" ? p.ring : p.tag) = unsigned(v);
        } else if (key == timeField && std::isfinite(v)) {
            double scaled = v * (unit == "s" ? 1e9 : unit == "ms" ? 1e6 : unit == "us" ? 1e3 : 1.);
            check(std::abs(scaled) <= 9007199254740991.,
                  "floating point timestamp lacks ns precision, use integer fields");
            p.raw = Ns(std::llround(scaled));
        }
    }
    void binary(const vector<Field> &fields, size_t width, size_t height, size_t step, size_t stride,
                bool big, bool compressed, std::istream &in) {
        size_t count = product(width, height);
        check(product(width, step) <= stride && count <= 10000000, "invalid point stride or scan size");
        size_t length = product(stride, height);
        std::set<string> seen;
        for (auto &f : fields) {
            check(f.offset <= step && product(f.count, f.bytes) <= step - f.offset, "field outside point");
            check(f.name == "_" || seen.insert(f.name).second, "duplicate field");
            if (f.name == "x" || f.name == "y" || f.name == "z" || f.name == timeField)
                check(f.count == 1, "expected scalar field");
        }
        for (auto axis : {"x", "y", "z"})
            check(seen.count(axis) > 0, "missing coordinate");
        auto payload = compressed ? decompress(in, length, job) : read(in, length);
        // PCL LMS400 stores zero padding after the declared compressed payload.
        if (compressed) {
            size_t padding = 0;
            char tail;
            while (in.get(tail))
                check(tail == 0 && ++padding <= 4096, "unexpected compressed PCD trailer");
        }
        check(in.peek() == EOF, "unexpected bytes after cloud");
        for (size_t i = 0; i < count; ++i) {
            CloudPoint p;
            for (auto &f : fields) {
                size_t offset = compressed ? f.offset * count + i * f.count * f.bytes
                                           : i / width * stride + i % width * step + f.offset;
                auto u = bits(payload.data() + offset, f.bytes, big);
                if (f.kind == 'F') {
                    double v;
                    if (f.bytes == 4) {
                        float x;
                        auto word = uint32_t(u);
                        std::memcpy(&x, &word, 4);
                        v = x;
                    } else
                        std::memcpy(&v, &u, 8);
                    set(p, f.name, v);
                } else {
                    if (f.kind == 'I' && f.bytes < 8 && (u >> (f.bytes * 8 - 1)))
                        u |= ~uint64_t(0) << (f.bytes * 8);
                    auto v = int64_t(u);
                    if (f.name == timeField)
                        p.raw = parseTime(f.kind == 'I' ? std::to_string(v) : std::to_string(u), unit);
                    else
                        set(p, f.name, f.kind == 'I' ? double(v) : double(u));
                }
            }
            push(p);
        }
    }
    void table(std::istream &in, vector<string> keys, bool csv, size_t expected = 0) {
        string line;
        size_t lineNo = 0;
        if (csv) {
            check(bool(std::getline(in, line)), "empty point table");
            if (line.rfind("\xef\xbb\xbf", 0) == 0)
                line.erase(0, 3);
            keys = tokens(line, true);
            lineNo++;
        }
        for (auto axis : {"x", "y", "z"})
            check(std::count(keys.begin(), keys.end(), axis) == 1, "missing or duplicate coordinate");
        std::set<string> seen;
        for (auto &k : keys)
            check(k == "_" || seen.insert(k).second, "duplicate field");
        while (std::getline(in, line)) {
            ++lineNo;
            if (line.empty() || line[0] == '#')
                continue;
            auto row = tokens(line, csv);
            if (row.empty())
                continue;
            if (!expected && !csv && keys.size() == 3 && row.size() == 4)
                keys.push_back("intensity");
            check(row.size() == keys.size(), "invalid cloud row " + std::to_string(lineNo));
            CloudPoint p;
            auto id = scan.id;
            std::optional<Ns> stamp;
            for (size_t j = 0; j < keys.size(); ++j) {
                auto &key = keys[j];
                auto &v = row[j];
                if (csv && key == "scan_id") {
                    check(!v.empty(), "empty scan_id");
                    id = v;
                } else if (csv && key == "scan_ns") {
                    if (!v.empty())
                        stamp = parseTime(v);
                } else if (key == timeField) {
                    if (!v.empty())
                        p.raw = parseTime(v, unit);
                } else if (!v.empty() || key == "x" || key == "y" || key == "z")
                    set(p, key, real(v));
            }
            if (id != scan.id && !scan.points.empty())
                finish();
            scan.id = id;
            if (stamp) {
                check(!scan.stamp || scan.stamp == stamp, "conflicting scan_ns");
                scan.stamp = stamp;
            }
            push(p);
        }
        check(in.eof() && (!expected || expected == source), "point count mismatch");
    }
    void pcd(std::istream &in) {
        std::map<string, vector<string>> hdr;
        string line;
        while (std::getline(in, line)) {
            auto v = tokens(line);
            if (v.empty() || v.front()[0] == '#')
                continue;
            auto key = v.front();
            v.erase(v.begin());
            check(!v.empty() && hdr.emplace(key, v).second, "invalid PCD header");
            if (key == "DATA")
                break;
        }
        auto integer = [](const string &s) { return bounded(parseTime(s)); };
        auto w = integer(hdr.at("WIDTH").at(0)), h = integer(hdr.at("HEIGHT").at(0));
        check(product(w, h) == integer(hdr.at("POINTS").at(0)), "PCD shape mismatch");
        string mode = hdr.at("DATA").at(0);
        check(mode == "binary" || mode == "binary_compressed" || mode == "ascii", "unknown PCD encoding");
        vector<Field> fields;
        vector<string> keys;
        size_t step = 0;
        for (size_t i = 0; i < hdr.at("FIELDS").size(); ++i) {
            auto key = hdr.at("FIELDS")[i];
            auto bytes = integer(hdr.at("SIZE").at(i));
            auto type = hdr.at("TYPE").at(i);
            auto count = hdr.count("COUNT") ? integer(hdr.at("COUNT").at(i)) : 1;
            check((type == "I" || type == "U" || type == "F") &&
                      (bytes == 1 || bytes == 2 || bytes == 4 || bytes == 8) && (type != "F" || bytes >= 4) &&
                      count <= 65536,
                  "invalid PCD field");
            fields.push_back({key, type[0], bytes, count, step});
            step += product(bytes, count);
            check(step <= limit, "invalid point stride");
            keys.push_back(key);
            keys.insert(keys.end(), count - 1, "_");
        }
        if (mode == "ascii")
            table(in, keys, false, w * h);
        else
            binary(fields, w, h, step, product(w, step), false, mode == "binary_compressed", in);
    }
    void ros(std::istream &in) {
        vector<Field> fields;
        for (auto &f : spec.at("fields")) {
            int type = f.at("datatype");
            check(type >= 1 && type <= 8, "unknown PointField datatype");
            constexpr size_t sizes[] = {0, 1, 1, 2, 2, 4, 4, 4, 8};
            fields.push_back({f.at("name").get<string>(), " IUIUIUFF"[type], sizes[type],
                              bounded(f.at("count")), f.at("offset").get<size_t>()});
        }
        binary(fields, bounded(spec.at("width")), bounded(spec.at("height")), bounded(spec.at("point_step")),
               bounded(spec.at("row_step")), spec.at("is_bigendian"), false, in);
    }
    void livox(std::istream &in) {
        auto msg = J::parse(in);
        auto stamp = parseTime(msg.at("timebase").dump());
        check(!scan.stamp || scan.stamp == stamp, "Livox timebase mismatch");
        scan.stamp = stamp;
        check(msg.at("point_num") == msg.at("points").size() && msg.at("points").is_array(),
              "Livox count mismatch");
        check(timeField.empty() || timeField == "offset_time", "Livox requires offset_time");
        for (auto &v : msg.at("points")) {
            CloudPoint p;
            for (auto key : {"x", "y", "z"})
                set(p, key, v.at(key).get<double>());
            set(p, "ring", v.at("line"));
            set(p, "tag", v.at("tag"));
            set(p, "intensity", v.at("reflectivity"));
            check(*p.ring <= 255 && *p.tag <= 255 && *p.intensity >= 0 && *p.intensity <= 255,
                  "invalid Livox field");
            auto offset = parseTime(v.at("offset_time").dump());
            check(offset >= 0 && offset <= 4294967295LL, "invalid Livox offset");
            if (!timeField.empty())
                p.raw = parseTime(std::to_string(offset), unit);
            push(p);
        }
    }
};
} // namespace
void decodeCloud(const J &spec, const fs::path &path, Job &job, const ScanConsumer &cb) {
    Reader r(spec, job, cb);
    std::ifstream in(path, std::ios::binary);
    check(bool(in), "cannot open point data");
    string format = spec.at("format");
    if (format == "pcd")
        r.pcd(in);
    else if (format == "xyz")
        r.table(in, {"x", "y", "z"}, false);
    else if (format == "table")
        r.table(in, {}, true);
    else if (format == "pointcloud2")
        r.ros(in);
    else if (format == "livox")
        r.livox(in);
    else
        throw std::invalid_argument("unknown cloud format");
    r.finish();
}
} // namespace studio
