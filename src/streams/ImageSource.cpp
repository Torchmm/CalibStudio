#include "ImageSource.hpp"
#include "storage/ProjectStore.hpp"
#include <openssl/evp.h>
#include <algorithm>
#include <memory>
#include <regex>

namespace studio {
using namespace mono;
string hashFile(const fs::path &file, Job &job) {
    std::ifstream stream(file, std::ios::binary);
    std::unique_ptr<EVP_MD_CTX, decltype(&EVP_MD_CTX_free)> ctx(EVP_MD_CTX_new(), EVP_MD_CTX_free);
    if (!stream || !ctx || EVP_DigestInit_ex(ctx.get(), EVP_sha256(), nullptr) != 1)
        throw std::runtime_error("读取失败");
    vector<char> buffer(256 * 1024);
    while (stream) {
        job.check();
        stream.read(buffer.data(), buffer.size());
        if (EVP_DigestUpdate(ctx.get(), buffer.data(), size_t(stream.gcount())) != 1)
            throw std::runtime_error("校验失败");
    }
    unsigned char digest[EVP_MAX_MD_SIZE];
    unsigned size = 0;
    if (!stream.eof() || stream.bad() || EVP_DigestFinal_ex(ctx.get(), digest, &size) != 1)
        throw std::runtime_error("校验失败");
    std::ostringstream out;
    for (unsigned i = 0; i < size; i++)
        out << std::hex << std::setw(2) << std::setfill('0') << int(digest[i]);
    return out.str();
}
namespace {
string lower(string text) {
    for (auto &c : text)
        c = char(std::tolower((unsigned char)c));
    return text;
}
string suggest(const fs::path &p) {
    static const std::regex cameraId("(cam(?:era)?|imu|lidar)[_-]?([0-9]+)(?:[^a-z0-9]|$)");
    for (auto file = p; !file.empty();) {
        auto name = lower(file.filename().u8string());
        std::smatch m;
        if (std::regex_search(name, m, cameraId)) {
            string kind = m[1].str();
            return (kind == "camera" ? "cam" : kind) + m[2].str();
        }
        if (file == file.parent_path())
            break;
        file = file.parent_path();
    }
    return "cam0";
}
J profile(const fs::path &file) {
    if (fs::file_size(file) > 16 * 1024 * 1024)
        throw std::invalid_argument("参数文件过大");
    auto raw = bytes(file);
    if (J::accept(raw)) {
        auto data = J::parse(raw);
        if (data.contains("frames") || data.contains("mono"))
            throw std::invalid_argument("工程文件请用「打开」");
        auto cam = loadCamera(data);
        int w = data.at("image_size").at(0), h = data.at("image_size").at(1);
        if (w <= 0 || h <= 0)
            throw std::invalid_argument("无效图像尺寸");
        return {{"model", models.at(cam.m)},
                {"parameters", cam.params()},
                {"size", {w, h}},
                {"version", data.value("run_id", "external")}};
    }
    cv::FileStorage f(raw, cv::FileStorage::READ | cv::FileStorage::MEMORY);
    cv::Mat k, d;
    f["camera_matrix"] >> k;
    f["distortion_coefficients"] >> d;
    string model = f["distortion_model"].string();
    int w = int(f["image_width"]), h = int(f["image_height"]);
    if (w <= 0 || h <= 0 || k.rows != 3 || k.cols != 3 || k.channels() != 1 || d.channels() != 1 ||
        !((model == "plumb_bob" && d.total() == 5) || (model == "equidistant" && d.total() == 4)))
        throw std::invalid_argument("仅支持 plumb_bob 5 项或 equidistant 4 项");
    k.convertTo(k, CV_64F);
    d.convertTo(d, CV_64F);
    if (!cv::checkRange(k) || !cv::checkRange(d) || k.at<double>(0, 1) != 0 || k.at<double>(1, 0) != 0 ||
        k.at<double>(2, 0) != 0 || k.at<double>(2, 1) != 0 || k.at<double>(2, 2) != 1)
        throw std::invalid_argument("不支持的内参矩阵");
    Camera cam;
    cam.m = model == "plumb_bob" ? 0 : 1;
    cam.a = {k.at<double>(0, 0), k.at<double>(1, 1), k.at<double>(0, 2), k.at<double>(1, 2)};
    std::copy_n(d.ptr<double>(), d.total(), cam.a.begin() + 4);
    camera(models[cam.m], cam.params());
    return {{"model", models[cam.m]}, {"parameters", cam.params()}, {"size", {w, h}}, {"version", "OpenCV"}};
}
J scan(const fs::path &file, Job &job) {
    auto ext = lower(file.extension().u8string());
    J row = {{"path", file.generic_u8string()},
             {"channel", suggest(file)},
             {"kind", "other"},
             {"problem", ""},
             {"size", {0, 0}},
             {"encoding", ext},
             {"bytes", 0},
             {"exposure_ns", nullptr},
             {"stamp_ns", nullptr},
             {"trigger_id", nullptr},
             {"time_source", "unknown"}};
    try {
        if (!fs::is_regular_file(file))
            throw std::invalid_argument("不是普通文件或文件已丢失");
        row["bytes"] = fs::file_size(file);
        if (ext == ".bag" || ext == ".mcap" || ext == ".db3" || ext == ".sbin") {
            row["kind"] = "package";
            throw std::invalid_argument(ext == ".sbin" ? "未安装 SensorStudio SDK" : "未连接 ROS 数据桥");
        }
        if (ext == ".jpeg" || ext == ".jpg" || ext == ".bmp" || ext == ".webp" || ext == ".png") {
            row["kind"] = "image";
            auto raw = bytes(file);
            auto mat = cv::imdecode(cv::Mat(1, int(raw.size()), CV_8U, raw.data()), cv::IMREAD_UNCHANGED);
            if (mat.empty())
                throw std::invalid_argument("图像解码失败");
            row["hash"] = digest(raw);
            row["size"] = {mat.cols, mat.rows};
            row["valid_rect"] = {0, 0, mat.cols, mat.rows};
            row["encoding"] =
                std::to_string(mat.elemSize1() * 8) + " bit × " + std::to_string(mat.channels());
        } else if (ext == ".json" || ext == ".yaml" || ext == ".yml") {
            row["kind"] = "profile";
            auto cal = profile(file);
            row["hash"] = hashFile(file, job);
            row["size"] = cal.at("size");
            row["encoding"] = cal.at("model");
            row["profile"] = cal;
        } else if (ext == ".mp4" || ext == ".avi" || ext == ".mov" || ext == ".mkv" || ext == ".webm") {
            row["kind"] = "video";
            row["hash"] = hashFile(file, job);
        } else
            throw std::invalid_argument("此导入器不支持该格式");
    } catch (const std::invalid_argument &e) {
        row["problem"] = e.what();
    } catch (const std::exception &) {
        row["problem"] = row.at("kind") == "profile" ? "内参格式或字段无效" : "读取或解码失败";
    }
    return row;
}
bool selected(const J &row, const J &catalog) {
    return row.at("problem") == "" && row.at("kind") == "image" &&
           row.at("channel") == catalog.at("active_channel") && row.at("size") == catalog.at("size");
}
} // namespace
J relocateCatalog(J data, const fs::path &from, const fs::path &to) {
    if (data.is_null())
        return data;
    if (data.at("parser_version") != 1 || !data.at("files").is_array() ||
        !data.at("active_channel").is_string())
        throw std::invalid_argument("invalid catalog");
    for (auto &row : data.at("files")) {
        for (auto key : {"path", "kind", "channel", "problem", "encoding"})
            if (!row.at(key).is_string())
                throw std::invalid_argument("invalid catalog field");
        auto &s = row.at("size");
        if (!s.is_array() || s.size() != 2 || !s[0].is_number_integer() || !s[1].is_number_integer())
            throw std::invalid_argument("invalid image size");
        if (row.at("problem") == "" &&
            (!row.at("hash").is_string() || row.at("hash").get<string>().size() != 64))
            throw std::invalid_argument("invalid catalog hash");
        if (row.contains("profile")) {
            auto &p = row.at("profile");
            camera(p.at("model"), p.at("parameters"));
            if (p.at("size") != s)
                throw std::invalid_argument("invalid profile size");
        }
        for (auto key : {"path", "video"}) {
            if (!row.contains(key))
                continue;
            auto file = (from / fs::u8path(row.at(key).get<string>())).lexically_normal();
            if (!file.is_absolute())
                throw std::invalid_argument("expected a resolved file path");
            auto rel = to.empty() ? fs::path{} : file.lexically_relative(to);
            row[key] = (rel.empty() ? file : rel).generic_u8string();
        }
    }
    return data;
}
J scanInputs(const Paths &sources, Job &job) {
    std::set<fs::path> files;
    for (auto &root : sources) {
        job.check();
        auto path = fs::absolute(root).lexically_normal();
        if (fs::is_directory(path)) {
            for (auto &entry :
                 fs::recursive_directory_iterator(path, fs::directory_options::skip_permission_denied)) {
                job.check();
                if (!entry.is_symlink() && entry.is_regular_file())
                    files.insert(entry.path());
            }
        } else
            files.insert(path);
    }
    J catalog = {{"parser_version", 1}, {"files", J::array()}};
    std::set<string> hashes;
    for (auto &file : files) {
        job.check("读取 " + file.filename().u8string());
        auto item = scan(file, job);
        if (item["problem"] == "" && item["kind"] == "image" &&
            !hashes.insert(item["hash"].get<string>()).second)
            item["problem"] = "重复图像";
        catalog["files"].push_back(std::move(item));
    }
    return catalog;
}
J inputSummary(const J &catalog) {
    int images = 0, skipped = 0, profiles = 0;
    for (auto &row : catalog.at("files")) {
        if (row.at("problem") != "")
            ++skipped;
        else if (row.at("kind") == "profile")
            ++profiles;
        else if (selected(row, catalog))
            ++images;
    }
    return {{"images", images},
            {"profiles", profiles},
            {"skipped", skipped},
            {"total", catalog.at("files").size()}};
}
Request indexImages(const J &catalog, BoardSpec board, Job &job) {
    Request r;
    r.board = board;
    Paths paths;
    std::map<string, string> expected;
    for (auto &row : catalog.at("files")) {
        if (!selected(row, catalog))
            continue;
        auto file = fs::u8path(row.at("path").get<string>());
        if (paths.empty())
            r.root = file.parent_path();
        while (!r.root.empty()) {
            auto rel = file.lexically_relative(r.root);
            if (!rel.empty() && *rel.begin() != "..")
                break;
            if (r.root == r.root.parent_path())
                throw std::invalid_argument("请将同一路图像放在同一卷");
            r.root = r.root.parent_path();
        }
        paths.push_back(file);
        expected[file.generic_u8string()] = row.at("hash");
    }
    if (paths.empty())
        throw std::invalid_argument("没有与所选通道和尺寸匹配的照片");
    detect(r, job, paths);
    for (auto &f : r.frames) {
        auto file = (r.root / fs::u8path(f.path)).lexically_normal();
        if (f.hash != expected.at(file.generic_u8string()))
            throw std::runtime_error("扫描后文件已变化，请重新选择");
    }
    if (!r.w) {
        r.w = catalog.at("size").at(0);
        r.h = catalog.at("size").at(1);
    }
    return r;
}
J importImages(const fs::path &config, const fs::path &project, bool preview, Job &job) {
    auto cfg = J::parse(bytes(config));
    Paths files;
    for (auto &p : cfg.at("paths"))
        files.push_back(fs::absolute(config).parent_path() / fs::u8path(p.get<string>()));
    auto data = scanInputs(files, job);
    auto mapping = cfg.value("mapping", J::object());
    for (auto &row : data.at("files")) {
        auto channel = row.at("channel").get<string>();
        row["channel"] = mapping.value(channel, channel);
        if (row.at("kind") == "video")
            row["problem"] = "请用桌面向导提帧";
    }
    data["active_channel"] = cfg.at("active_channel");
    data["size"] = cfg.at("size");
    if (!data.at("active_channel").is_string() || data.at("active_channel") == "" ||
        !data.at("size").is_array() || data.at("size").size() != 2)
        throw std::invalid_argument("invalid channel or resolution");
    auto &b = cfg.at("board");
    BoardSpec board{b.at("inner_cols"), b.at("inner_rows"), b.at("square_mm").get<double>() / 1000};
    if (board.cols < 3 || board.cols > 100 || board.rows < 3 || board.rows > 100 || !(board.step > 0) ||
        b.value("type", "checkerboard") != "checkerboard")
        throw std::invalid_argument("invalid checkerboard");
    auto out = fs::absolute(project).lexically_normal();
    if (out.filename() != "project.json" || fs::exists(out.parent_path()))
        throw std::invalid_argument("expected a new folder ending in /project.json");
    auto receipt = inputSummary(data);
    if (receipt.at("images") == 0)
        throw std::invalid_argument("no matching images");
    if (!preview) {
        auto input = indexImages(data, board, job);
        RunSet empty;
        empty.fingerprint = key(input);
        auto snapshot = projectData(input, empty, out.parent_path());
        snapshot["catalog"] = relocateCatalog(data, {}, out.parent_path());
        job.check();
        createFromSnapshot(snapshot, out.parent_path());
    }
    receipt["project"] = out.generic_u8string();
    receipt["phase"] = preview ? "preview" : "indexed";
    return receipt;
}
} // namespace studio
