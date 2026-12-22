#include "TargetRegistry.hpp"
#include <opencv2/features2d.hpp>
namespace studio {
using namespace mono;
namespace {
struct Observations {
    vector<int> ids;
    vector<cv::Point2f> pixels;
    string rejection;
};
Observations codedPoints(const Target &t, const cv::Mat &gray) {
    using namespace cv::aruco;
    vector<vector<cv::Point2f>> marks;
    vector<int> tags;
    DetectorParameters params;
    params.cornerRefinementMethod = CORNER_REFINE_SUBPIX;
    ArucoDetector(t.codes(), params).detectMarkers(gray, marks, tags);
    bool april = t.kind == "aprilgrid";
    std::set<int> seen;
    Observations obs;
    for (size_t i = 0; i < tags.size(); ++i) {
        int local = tags[i] - t.first;
        if (local < 0 || local >= t.cols * t.rows / (april ? 1 : 2))
            return {{}, {}, "foreign_marker"};
        if (!seen.insert(tags[i]).second)
            return {{}, {}, "duplicate_marker"};
        if (april) {
            for (int k = 0; k < 4; k++) {
                obs.ids.push_back(4 * local + k);
                obs.pixels.push_back(marks[i][k]);
            }
        }
    }
    if (!april && !tags.empty())
        CharucoDetector(t.charuco()).detectBoard(gray, obs.pixels, obs.ids, marks, tags);
    return obs;
}
Observations gridPoints(const Target &t, const cv::Mat &gray, bool exhaustive) {
    Observations obs;
    cv::Size pattern(t.cols, t.rows);
    bool found = false;
    if (t.kind == "checkerboard") {
        found = cv::findChessboardCornersSB(gray, pattern, obs.pixels,
                                            cv::CALIB_CB_NORMALIZE_IMAGE | cv::CALIB_CB_ACCURACY);
        if (!found && exhaustive)
            found = cv::findChessboardCornersSB(gray, pattern, obs.pixels,
                                                cv::CALIB_CB_EXHAUSTIVE | cv::CALIB_CB_ACCURACY);
        if (!found && exhaustive)
            found = cv::findChessboardCornersSB(gray, pattern, obs.pixels, cv::CALIB_CB_EXHAUSTIVE);
    } else {
        cv::SimpleBlobDetector::Params params;
        params.filterByColor = true;
        params.blobColor = 0;
        params.filterByArea = true;
        params.minArea = 10;
        params.maxArea = float(gray.total() * .12);
        params.filterByInertia = false;
        params.filterByCircularity = false;
        params.filterByConvexity = false;
        int mode = t.kind == "circles" ? cv::CALIB_CB_SYMMETRIC_GRID : cv::CALIB_CB_ASYMMETRIC_GRID;
        auto blob = cv::SimpleBlobDetector::create(params);
        found = cv::findCirclesGrid(gray, pattern, obs.pixels, mode, blob);
        if (!found)
            found = cv::findCirclesGrid(gray, pattern, obs.pixels, mode | cv::CALIB_CB_CLUSTERING, blob);
    }
    if (!found || int(obs.pixels.size()) != t.count())
        return {{}, {}, "incomplete_pattern"};
    for (int i = 0; i < t.count(); i++)
        obs.ids.push_back(i);
    return obs;
}
} // namespace
TargetView detectTarget(const Target &t, const cv::Mat &image, bool exhaustive) {
    if (image.empty() || image.depth() != CV_8U)
        throw std::invalid_argument("expected decoded 8-bit image");
    cv::Mat gray, overlay;
    if (image.channels() == 1)
        gray = image;
    else
        cv::cvtColor(image, gray, cv::COLOR_BGR2GRAY);
    cv::cvtColor(gray, overlay, cv::COLOR_GRAY2BGR);
    auto obs = t.coded() ? codedPoints(t, gray) : gridPoints(t, gray, exhaustive);
    J data = {{"board_id", t.id},
              {"template_hash", digest(t.config().dump())},
              {"image_size", {image.cols, image.rows}},
              {"expected_points", t.count()},
              {"points", J::array()},
              {"orientation_resolved", false},
              {"usable_for_rig", false},
              {"measured_scale", t.measured ? J(t.scale()) : J(nullptr)},
              {"reason", obs.rejection}};
    if (obs.ids.empty()) {
        if (obs.rejection.empty())
            data["reason"] = "no_markers";
        return {overlay, data};
    }
    vector<cv::Point2f> pattern;
    std::set<int> unique;
    for (size_t i = 0; i < obs.ids.size(); i++) {
        int id = obs.ids[i];
        if (!unique.insert(id).second)
            throw std::invalid_argument("duplicate point id");
        auto object = t.point(id);
        auto p = obs.pixels.at(i);
        if (!(p.x >= 0 && p.y >= 0 && p.x < gray.cols && p.y < gray.rows))
            throw std::invalid_argument("invalid pixel");
        pattern.emplace_back(float(object.x), float(object.y));
        J point = {{"id", id},
                   {"uv", {p.x, p.y}},
                   {"xyz_m", {object.x * t.scale() * .001, object.y * t.scale() * .001, t.offset * .001}}};
        if (t.kind == "aprilgrid") {
            point["marker_id"] = t.first + id / 4;
            point["corner"] = id % 4;
        }
        data["points"].push_back(std::move(point));
        cv::circle(overlay, p, 4, {0, 213, 170}, -1, cv::LINE_AA);
        cv::putText(overlay, std::to_string(id), p + cv::Point2f(5, -4), cv::FONT_HERSHEY_SIMPLEX, .45,
                    {0, 90, 255}, 1, cv::LINE_AA);
    }
    data["partial"] = int(obs.ids.size()) != t.count();
    if (obs.ids.size() < 4) {
        data["reason"] = "too_few_points";
        return {overlay, data};
    }
    vector<cv::Point2f> hull;
    cv::convexHull(obs.pixels, hull);
    data["area_fraction"] = cv::contourArea(hull) / gray.total();
    auto H = cv::findHomography(pattern, obs.pixels, 0);
    if (H.empty() || !cv::checkRange(H) || cv::determinant(H) <= 0) {
        data["reason"] = "mirrored_or_degenerate";
        return {overlay, data};
    }
    vector<cv::Point2f> projected;
    cv::perspectiveTransform(pattern, projected, H);
    double rms = cv::norm(projected, obs.pixels) / std::sqrt(double(obs.ids.size()));
    data["planar_rms_px"] = rms;
    if (!t.coded())
        data["reason"] = "unverified_grid_orientation";
    else if (obs.ids.size() < 6)
        data["reason"] = "insufficient_coded_points";
    else if (!std::isfinite(rms) || rms > std::max(2., .005 * std::hypot(gray.cols, gray.rows)))
        data["reason"] = "inconsistent_geometry";
    else {
        data["orientation_resolved"] = true;
        data["usable_for_rig"] = t.measured.has_value();
        data["reason"] = t.measured ? "" : "unmeasured_print_scale";
    }
    return {overlay, data};
}
} // namespace studio
