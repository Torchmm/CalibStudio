#pragma once
#include "core/Types.hpp"
#include <optional>
#include <opencv2/objdetect/aruco_detector.hpp>
#include <opencv2/objdetect/charuco_detector.hpp>

namespace studio {
struct Target {
    mono::string id, kind, dictionary, source;
    int cols = 0, rows = 0, first = 0;
    double feature = 0, gap = 0, border = 0, marker = 0, thickness = 0, offset = 0;
    std::optional<double> measured;
    static Target parse(const mono::J &data);
    mono::J config() const;
    cv::Size2d extent() const;
    cv::Point2d point(int id) const;
    int count() const;
    double scale() const { return measured.value_or(feature) / feature; }
    bool coded() const { return kind == "aprilgrid" || kind == "charuco"; }
    cv::aruco::Dictionary codes() const;
    cv::aruco::CharucoBoard charuco() const;
};
struct TargetView {
    cv::Mat image;
    mono::J data;
};
cv::Mat drawTarget(const Target &target, bool numbered = false);
TargetView detectTarget(const Target &target, const cv::Mat &image, bool exhaustive = false);
mono::J exportTarget(const Target &target, const mono::fs::path &output, const mono::fs::path &photo = {});
} // namespace studio
