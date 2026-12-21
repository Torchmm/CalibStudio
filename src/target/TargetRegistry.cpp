#include "TargetRegistry.hpp"
#include "core/CalibrationService.hpp"
#include "io/PublishDirectory.hpp"
#include <numeric>
namespace studio {
using namespace mono;
namespace {
void require(bool ok, const char *reason) {
    if (!ok)
        throw std::invalid_argument(reason);
}
int integer(const J &x, int low, int high) {
    require(x.is_number_integer() && x.get<double>() >= low && x.get<double>() <= high,
            "invalid target count or id");
    return x.get<int>();
}
double length(const J &x, bool positive = false) {
    require(x.is_number() && std::isfinite(x.get<double>()) && x.get<double>() >= (positive ? .1 : 0) &&
                x.get<double>() <= 2000,
            "invalid target length in mm");
    return x.get<double>();
}
} // namespace
Target Target::parse(const J &j) {
    require(j.at("schema_version") == 2 && j.value("unit", "mm") == "mm" &&
                j.value("axes", "right-down") == "right-down" &&
                j.value("origin", "pattern_top_left") == "pattern_top_left",
            "expected v2 target in mm, right/down from pattern top left");
    Target t;
    t.id = j.at("board_id");
    t.kind = j.at("kind");
    require(t.id.find_first_not_of(" \t\r\n") != string::npos, "empty board ID");
    bool april = t.kind == "aprilgrid", ch = t.kind == "charuco",
         circles = t.kind == "circles" || t.kind == "asymmetric_circles";
    require(april || ch || circles || t.kind == "checkerboard", "unknown target kind");
    std::set<string> fields = {"schema_version",
                               "board_id",
                               "kind",
                               "cols",
                               "rows",
                               "feature_mm",
                               "border_mm",
                               "thickness_mm",
                               "face_offset_mm",
                               "measurement_source",
                               "measured_feature_mm",
                               "axes",
                               "origin",
                               "unit"};
    if (t.coded()) {
        fields.insert("dictionary");
        fields.insert("first_id");
    }
    if (april) {
        fields.insert("gap_mm");
        fields.insert("gap_ratio");
    }
    if (ch || circles)
        fields.insert("marker_mm");
    for (auto &entry : j.items())
        if (!fields.count(entry.key()))
            throw std::invalid_argument("unknown target field: " + entry.key());
    t.cols = integer(j.at("cols"), april ? 2 : 3, 100);
    t.rows = integer(j.at("rows"), april ? 2 : 3, 100);
    t.feature = length(j.at("feature_mm"), true);
    t.border = length(j.value("border_mm", J(12)), true);
    t.thickness = length(j.value("thickness_mm", J(0)));
    t.offset = j.value("face_offset_mm", 0.);
    require(std::isfinite(t.offset) && std::abs(t.offset) <= t.thickness,
            "face offset exceeds board thickness");
    if (j.contains("measured_feature_mm")) {
        t.measured = length(j.at("measured_feature_mm"), true);
        t.source = j.at("measurement_source");
        require(t.source.find_first_not_of(" \t\r\n") != string::npos && t.scale() > .5 && t.scale() < 1.5,
                "verify printed scale and measurement source");
    } else
        require(!j.contains("measurement_source"), "missing measured feature length");
    if (t.coded()) {
        t.dictionary = j.value("dictionary", april ? "36h11" : "4x4_250");
        t.first = integer(j.value("first_id", J(0)), 0, 4096);
        require(t.first + (april ? t.cols * t.rows : t.cols * t.rows / 2) <= t.codes().bytesList.rows,
                "marker ID exceeds dictionary");
    }
    if (april) {
        require(j.contains("gap_mm") != j.contains("gap_ratio"), "provide a gap in mm or a ratio, once");
        t.gap = j.contains("gap_ratio") ? j.at("gap_ratio").get<double>() * t.feature
                                        : length(j.at("gap_mm"), true);
        require(t.gap >= .1 * t.feature && t.gap <= 2000 && t.border >= .1 * t.feature,
                "insufficient marker separation or white border");
    }
    if (ch || circles) {
        t.marker = length(j.value("marker_mm", J(t.feature * (ch ? .7 : .4))), true);
        require(t.marker < t.feature * .92, "marker diameter or side must fit the pitch");
        if (circles)
            require(t.border > t.marker / 2, "dots extend beyond border");
    }
    auto size = t.extent();
    require(size.width <= 3000 && size.height <= 3000, "target too large");
    return t;
}
J Target::config() const {
    J j = {{"schema_version", 2},
           {"board_id", id},
           {"kind", kind},
           {"cols", cols},
           {"rows", rows},
           {"unit", "mm"},
           {"axes", "right-down"},
           {"origin", "pattern_top_left"},
           {"feature_mm", feature},
           {"border_mm", border},
           {"thickness_mm", thickness},
           {"face_offset_mm", offset}};
    if (measured) {
        j["measured_feature_mm"] = *measured;
        j["measurement_source"] = source;
    }
    if (coded()) {
        j["dictionary"] = dictionary;
        j["first_id"] = first;
    }
    if (kind == "aprilgrid")
        j["gap_mm"] = gap;
    if (marker > 0)
        j["marker_mm"] = marker;
    return j;
}
cv::aruco::Dictionary Target::codes() const {
    using namespace cv::aruco;
    if (kind == "aprilgrid") {
        if (dictionary == "36h11")
            return getPredefinedDictionary(DICT_APRILTAG_36h11);
        if (dictionary == "25h9")
            return getPredefinedDictionary(DICT_APRILTAG_25h9);
        if (dictionary == "16h5")
            return getPredefinedDictionary(DICT_APRILTAG_16h5);
    } else if (kind == "charuco") {
        if (dictionary == "4x4_250")
            return getPredefinedDictionary(DICT_4X4_250);
        if (dictionary == "5x5_1000")
            return getPredefinedDictionary(DICT_5X5_1000);
    }
    throw std::invalid_argument("dictionary does not match target type");
}
cv::aruco::CharucoBoard Target::charuco() const {
    vector<int> ids(cols * rows / 2);
    std::iota(ids.begin(), ids.end(), first);
    return cv::aruco::CharucoBoard({cols, rows}, float(feature), float(marker), codes(), ids);
}
cv::Size2d Target::extent() const {
    auto span = [&](int count, bool x) {
        if (kind == "aprilgrid")
            return count * feature + (count - 1) * gap;
        if (kind == "charuco")
            return count * feature;
        if (kind == "checkerboard")
            return (count + 1) * feature;
        if (kind == "asymmetric_circles" && x)
            return (2 * count - 1) * feature;
        return (count - 1) * feature;
    };
    return {span(cols, true) + 2 * border, span(rows, false) + 2 * border};
}
int Target::count() const {
    if (kind == "charuco")
        return (cols - 1) * (rows - 1);
    return cols * rows * (kind == "aprilgrid" ? 4 : 1);
}
cv::Point2d Target::point(int index) const {
    require(index >= 0 && index < count(), "point ID out of bounds");
    if (kind == "aprilgrid") {
        auto pitch = feature + gap;
        int id = index / 4, k = index % 4;
        return {(id % cols) * pitch + ((k == 1 || k == 2) ? feature : 0),
                (id / cols) * pitch + (k >= 2 ? feature : 0)};
    }
    int width = kind == "charuco" ? cols - 1 : cols;
    int x = index % width, y = index / width;
    if (kind == "checkerboard" || kind == "charuco")
        return {(x + 1) * feature, (y + 1) * feature};
    return {(kind == "asymmetric_circles" ? 2 * x + y % 2 : x) * feature, y * feature};
}
cv::Mat drawTarget(const Target &t, bool numbered) {
    auto mm = t.extent();
    double density = std::min(10., 5000. / std::max(mm.width, mm.height));
    auto px = [=](double x) { return cvRound(x * density); };
    require(px(t.feature) >= 16 && px(t.border) >= 2 && (!t.marker || px(t.marker) >= 8),
            "target detail too small to print");
    cv::Mat image(px(mm.height), px(mm.width), CV_8U, cv::Scalar(255));
    auto point = [&](cv::Point2d p) { return cv::Point(px(p.x + t.border), px(p.y + t.border)); };
    auto rect = [&](cv::Point a, int w, int h) { return cv::Rect(a.x, a.y, w, h); };
    if (t.kind == "charuco") {
        auto region = rect(point({0, 0}), px(t.cols * t.feature), px(t.rows * t.feature));
        cv::Mat board;
        t.charuco().generateImage(region.size(), board);
        board.copyTo(image(region));
    } else if (t.kind == "aprilgrid") {
        auto dict = t.codes();
        for (int i = 0; i < t.cols * t.rows; i++) {
            cv::Mat code;
            cv::aruco::generateImageMarker(dict, t.first + i, px(t.feature), code);
            code.copyTo(image(rect(point(t.point(i * 4)), code.cols, code.rows)));
        }
    } else if (t.kind == "checkerboard") {
        for (int y = 0; y <= t.rows; y++)
            for (int x = 0; x <= t.cols; x++)
                if ((x + y) % 2 == 0)
                    cv::rectangle(image,
                                  cv::Rect(point({x * t.feature, y * t.feature}),
                                           point({(x + 1) * t.feature, (y + 1) * t.feature})),
                                  cv::Scalar(0), cv::FILLED);
    } else
        for (int i = 0; i < t.count(); i++)
            cv::circle(image, point(t.point(i)), px(t.marker / 2), cv::Scalar(0), cv::FILLED);
    if (numbered) {
        cv::cvtColor(image, image, cv::COLOR_GRAY2BGR);
        for (int i = 0; i < t.count(); i++) {
            if (t.kind == "aprilgrid" && i % 4)
                continue;
            auto p = point(t.point(i));
            cv::circle(image, p, 4, {30, 100, 255}, -1);
            cv::putText(image, std::to_string(t.kind == "aprilgrid" ? t.first + i / 4 : i),
                        p + cv::Point(6, -6), cv::FONT_HERSHEY_SIMPLEX, .65, {20, 85, 255}, 2);
        }
    }
    return image;
}
J exportTarget(const Target &target, const fs::path &output, const fs::path &photo) {
    auto out = fs::absolute(output).lexically_normal();
    if (fs::exists(out) || out.filename().empty())
        throw std::invalid_argument("expected new output folder");
    auto tmp = out;
    tmp += ".partial-" + std::to_string(cv::getTickCount());
    if (!fs::create_directories(tmp))
        throw std::runtime_error("cannot create output folder");
    try {
        auto extent = target.extent();
        J receipt = {{"board_id", target.id},
                     {"width_mm", extent.width},
                     {"height_mm", extent.height},
                     {"points", target.count()},
                     {"template_hash", digest(target.config().dump())}};
        writeFile(tmp / "target.json", target.config().dump(2));
        saveImage(tmp / "board.png", drawTarget(target));
        saveImage(tmp / "numbered.png", drawTarget(target, true));
        if (!photo.empty()) {
            auto raw = bytes(photo);
            if (raw.empty())
                throw std::invalid_argument("image is unavailable");
            auto im = cv::imdecode(cv::Mat(1, int(raw.size()), CV_8U, raw.data()),
                                   cv::IMREAD_COLOR | cv::IMREAD_IGNORE_ORIENTATION);
            auto obs = detectTarget(target, im);
            obs.data["image_sha256"] = digest(raw);
            writeFile(tmp / "observation.json", obs.data.dump(2));
            saveImage(tmp / "overlay.png", obs.image);
            receipt["detected"] = obs.data.at("points").size();
            receipt["usable_for_rig"] = obs.data.at("usable_for_rig");
            receipt["reason"] = obs.data.at("reason");
        }
        writeFile(tmp / "layout.json", receipt.dump(2));
        Job job;
        publishDirectory(tmp, out, job);
        return receipt;
    } catch (...) {
        std::error_code ec;
        fs::remove_all(tmp, ec);
        throw;
    }
}
} // namespace studio
