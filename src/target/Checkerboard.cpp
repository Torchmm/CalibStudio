#include "Detect.hpp"
namespace mono {
string bytes(fs::path p) {
    std::ifstream f(p, std::ios::binary);
    std::ostringstream s;
    s << f.rdbuf();
    return s.str();
}
static cv::Mat decode(const string &s, int flag) {
    return s.empty() ? cv::Mat() : cv::imdecode(cv::Mat(1, int(s.size()), CV_8U, (void *)s.data()), flag);
}
cv::Mat image(fs::path p) {
    return decode(bytes(p), cv::IMREAD_COLOR | cv::IMREAD_IGNORE_ORIENTATION);
}
void saveImage(fs::path p, const cv::Mat &im) {
    vector<uchar> b;
    cv::imencode(p.extension().string(), im, b);
    std::ofstream f(p, std::ios::binary);
    f.write((char *)b.data(), b.size());
    f.close();
    if (!f)
        throw std::runtime_error("image write failed");
}
static int orientation(const string &s) {
    auto a = s.find(string("Exif\0\0", 6));
    if (a == string::npos)
        return 1;
    a += 6;
    auto get = [&](size_t offset, int n) {
        unsigned u = 0;
        if (a + offset + n > s.size())
            return u;
        for (int i = 0; i < n; i++)
            u = u * 256 + (unsigned char)s[a + offset + (s[a] == 'I' ? n - 1 - i : i)];
        return u;
    };
    size_t pos = get(4, 4);
    for (unsigned i = 0; i < get(pos, 2); i++) {
        size_t t = pos + 2 + i * 12;
        if (get(t, 2) == 274)
            return int(get(t + 8, 2));
    }
    return 1;
}
vector<string> csvRow(string s) {
    vector<string> a(1);
    bool quoted = false;
    for (size_t i = 0; i < s.size(); i++) {
        char c = s[i];
        if (c == '"') {
            if (quoted && i + 1 < s.size() && s[i + 1] == '"') {
                a.back() += c;
                i++;
            } else
                quoted = !quoted;
        } else if (c == ',' && !quoted)
            a.emplace_back();
        else if (c != '\r')
            a.back() += c;
    }
    return a;
}
static bool topology(Frame &f, BoardSpec b) {
    if (f.uv.size() != b.cols * b.rows)
        return false;
    double sign = 0;
    for (int i = 0; i < int(f.uv.size()); i++) {
        auto p = f.uv[i];
        if (!(p.x >= 0 && p.y >= 0 && p.x < f.w && p.y < f.h))
            return false;
        if (i % b.cols && i >= b.cols) {
            double d = (f.uv[i - 1] - p).cross(f.uv[i - b.cols] - p);
            if (abs(d) < 1 || sign * d < 0)
                return false;
            sign = d;
        }
    }
    return true;
}
static void board(Frame &f, cv::Mat g, BoardSpec b, fs::path path, bool cache) {
    if (cache && fs::exists(path))
        try {
            auto j = J::parse(bytes(path));
            auto checksum = j.at("checksum");
            j.erase("checksum");
            if (checksum != digest(path.stem().u8string() + j.dump()))
                throw std::invalid_argument("damaged detection cache");
            f.method = j.at("method");
            for (auto &p : j.at("uv"))
                f.uv.emplace_back(p.at(0).get<double>(), p.at(1).get<double>());
            f.cached = topology(f, b);
        } catch (...) {
        }
    if (!f.cached) {
        f.uv.clear();
        cv::Size sz(b.cols, b.rows);
        vector<cv::Point2f> pts;
        f.method = "SB";
        if (!cv::findChessboardCornersSB(g, sz, pts, cv::CALIB_CB_NORMALIZE_IMAGE)) {
            f.method = "SB+";
            if (!cv::findChessboardCornersSB(g, sz, pts,
                                             cv::CALIB_CB_NORMALIZE_IMAGE | cv::CALIB_CB_EXHAUSTIVE |
                                                 cv::CALIB_CB_ACCURACY)) {
                f.method = "classic";
                if (!cv::findChessboardCorners(g, sz, pts)) {
                    f.reason = "incomplete board: check inner dimensions and lighting";
                    return;
                }
                cv::cornerSubPix(g, pts, {5, 5}, {-1, -1}, {3, 40, .001});
            }
        }
        f.uv.assign(pts.begin(), pts.end());
        if (!topology(f, b)) {
            f.reason = "bad topology";
            f.uv.clear();
            return;
        }
        if (cache) {
            J j;
            j["method"] = f.method;
            for (auto p : f.uv)
                j["uv"].push_back({p.x, p.y});
            j["checksum"] = digest(path.stem().u8string() + j.dump());
            std::error_code ec;
            fs::create_directories(path.parent_path(), ec);
            std::ofstream(path) << j;
        }
    }
    vector<cv::Point2f> hull;
    vector<cv::Point2f> pts(f.uv.begin(), f.uv.end());
    cv::convexHull(pts, hull);
    f.area = cv::contourArea(hull) / (f.w * double(f.h));
    for (auto p : f.uv)
        f.center += p;
    f.center *= 1. / f.uv.size();
}
static bool similar(const Frame &a, const Frame &b) {
    if (a.uv.empty() || a.uv.size() != b.uv.size() || a.w != b.w || a.h != b.h)
        return false;
    double forward = 0, reverse = 0;
    for (size_t i = 0; i < a.uv.size(); i++) {
        forward += norm(a.uv[i] - b.uv[i]);
        reverse += norm(a.uv[i] - b.uv[b.uv.size() - 1 - i]);
    }
    return std::min(forward, reverse) < .008 * a.w * a.uv.size();
}
void checkGrouping(const Request &r) {
    for (size_t i = 0; i < r.frames.size(); i++) {
        auto &f = r.frames[i];
        if (!f.active())
            continue;
        if (f.w && (r.w != f.w || r.h != f.h))
            throw std::invalid_argument("geometry mismatch " + f.path);
        if (f.group.empty())
            throw std::invalid_argument("missing capture group");
        for (size_t j = 0; j < i; j++) {
            auto &g = r.frames[j];
            if (g.active() && f.split != g.split && (f.group == g.group || similar(f, g)))
                throw std::invalid_argument("capture group or near duplicate split leak: " + f.path);
        }
    }
}
void checkFiles(const Request &r, Job &job) {
    for (auto &f : r.frames) {
        job.check();
        if (f.hash.empty())
            continue;
        auto file = r.root / fs::u8path(f.path);
        if (!fs::is_regular_file(file) || digest(bytes(file)) != f.hash)
            throw std::runtime_error("图像已变化，请重新检测并核对分组 " + f.path);
    }
}
bool needsDetection(const Request &r) {
    return r.detectedCols != r.board.cols || r.detectedRows != r.board.rows;
}
void redetect(Request &r, Job &job) {
    Request next = r;
    vector<fs::path> files;
    std::map<string, const Frame *> old;
    for (auto &f : r.frames) {
        files.push_back(r.root / fs::u8path(f.path));
        old.emplace(f.id, &f);
    }
    detect(next, job, files);
    for (auto &f : next.frames) {
        auto prev = old.at(f.id);
        f.split = prev->split;
        f.group = prev->group;
        f.enabled = prev->enabled;
        if (!needsDetection(r) && f.hash == prev->hash)
            f.excluded = prev->excluded;
        else if (!prev->excluded.empty())
            throw std::invalid_argument("角点编号或图像已变更，请先恢复排除点并复查");
    }
    checkGrouping(next);
    if (next.w != r.w || next.h != r.h)
        next.measurement = {};
    r = std::move(next);
}
void detect(Request &r, Job &job, vector<fs::path> files, bool cache, fs::path manifest) {
    auto b = r.board;
    if (b.cols < 3 || b.rows < 3 || b.cols > 100 || b.rows > 100 || !(b.step > 0 && std::isfinite(b.step)))
        throw std::invalid_argument("board");
    std::map<string, vector<string>> list;
    std::map<string, string> splits;
    if (!manifest.empty()) {
        std::ifstream in(manifest);
        string s;
        if (!getline(in, s))
            throw std::invalid_argument("manifest");
        while (getline(in, s)) {
            if (s.empty())
                continue;
            auto a = csvRow(s);
            if (a.size() != 4 || a[1].empty() || (a[3] != "0" && a[3] != "1") ||
                (a[2] != "fit" && a[2] != "holdout" && a[2] != "select") || list.count(a[0]) ||
                (splits.count(a[1]) && splits[a[1]] != a[2]))
                throw std::invalid_argument("manifest split overlap");
            list[a[0]] = a;
            splits[a[1]] = a[2];
        }
    }
    if (files.empty())
        for (auto &p : fs::recursive_directory_iterator(r.root))
            if (p.is_regular_file()) {
                string ext = p.path().extension().string();
                for (char &c : ext)
                    c = char(tolower((unsigned char)c));
                if (std::set<string>{".jpg", ".jpeg", ".png", ".bmp", ".webp"}.count(ext))
                    files.push_back(p.path());
            }
    r.detectedCols = b.cols;
    r.detectedRows = b.rows;
    std::sort(files.begin(), files.end());
    if (!manifest.empty())
        std::stable_partition(files.begin(), files.end(), [&](auto &p) {
            auto it = list.find(fs::relative(p, r.root).generic_u8string());
            return it != list.end() && it->second[3] == "1";
        });
    r.frames.clear();
    r.w = r.h = 0;
    std::set<string> seen;
    vector<string> groups;
    int orient = 0;
    for (auto &file : files) {
        auto path = fs::relative(file, r.root).generic_u8string();
        if (!manifest.empty() && !list.count(path))
            continue;
        job.check("检测 " + std::to_string(r.frames.size() + 1) + "/" + std::to_string(files.size()));
        auto &f = r.frames.emplace_back();
        f.path = path;
        f.id = digest(path).substr(0, 16);
        f.group = f.id;
        f.split = "fit";
        if (list.count(path)) {
            auto &a = list[path];
            f.group = a[1];
            f.split = a[2];
            f.enabled = a[3] == "1";
            list.erase(path);
        }
        auto s = bytes(file);
        f.hash = digest(s);
        f.orientation = orientation(s);
        try {
            auto im = decode(s, -1);
            if (im.empty()) {
                f.reason = "decode failed";
                continue;
            }
            f.w = im.cols;
            f.h = im.rows;
            f.channels = im.channels();
            f.depth = int(im.elemSize1() * 8);
            if (!seen.insert(f.hash).second) {
                f.reason = "duplicate";
                continue;
            }
            if (r.w && (f.w != r.w || f.h != r.h || f.orientation != orient)) {
                f.reason = "geometry mismatch";
                continue;
            }
            auto g = decode(s, cv::IMREAD_GRAYSCALE | cv::IMREAD_IGNORE_ORIENTATION);
            cv::Mat lap;
            cv::Laplacian(g, lap, CV_32F);
            cv::Scalar mean, sd;
            cv::meanStdDev(lap, mean, sd);
            f.sharp = sd[0] * sd[0];
            f.light = cv::mean(g)[0];
            board(f, g, b,
                  fs::temp_directory_path() / "CalibStudio-cache" /
                      (digest(f.hash + "raw-sb-v1-" + CV_VERSION + std::to_string(b.cols) + "x" +
                              std::to_string(b.rows)) +
                       ".json"),
                  cache);
            if (f.uv.empty())
                continue;
            r.w = f.w;
            r.h = f.h;
            orient = f.orientation;
            for (auto &other : r.frames) {
                if (&other == &f || !other.reason.empty() || other.uv.empty())
                    continue;
                double e = 0, d = 0;
                for (size_t i = 0; i < f.uv.size(); i++) {
                    e += norm(other.uv[i] - f.uv[i]);
                    d += norm(other.uv[i] - f.uv[f.uv.size() - 1 - i]);
                }
                if (std::min(e, d) < .008 * r.w * f.uv.size()) {
                    if (!manifest.empty() && f.split != other.split)
                        throw std::invalid_argument("near duplicate split leak");
                    if (manifest.empty())
                        f.group = other.group;
                    break;
                }
            }
            if (std::find(groups.begin(), groups.end(), f.group) == groups.end())
                groups.push_back(f.group);
        } catch (const cv::Exception &e) {
            f.reason = e.what();
        }
    }
    if (!list.empty())
        throw std::invalid_argument("manifest files missing");
    if (manifest.empty()) {
        int n = int(groups.size());
        int h = std::min(std::max(0, (n - 6) / 2), int(round(n * .15)));
        for (auto &f : r.frames)
            if (f.active()) {
                int i = int(std::find(groups.begin(), groups.end(), f.group) - groups.begin());
                f.split = i < n - 2 * h ? "fit" : i < n - h ? "select" : "holdout";
            }
    }
}
} // namespace mono
