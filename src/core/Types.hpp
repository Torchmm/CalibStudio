#pragma once
#include <array>
#include <atomic>
#include <filesystem>
#include <functional>
#include <fstream>
#include <iostream>
#include <set>
#include <json.hpp>
#include <opencv2/calib3d.hpp>
#include <opencv2/imgproc.hpp>
namespace mono {
namespace fs = std::filesystem;
using std::string;
using std::vector;
using J = nlohmann::json;
using V = cv::Vec3d;
using P = cv::Point2d;
struct Cancelled {};
struct Job {
    std::atomic_bool cancel{false};
    std::function<void(string)> progress;
    void check(string s = "") const {
        if (cancel)
            throw Cancelled{};
        if (progress && !s.empty())
            progress(s);
    }
};
struct BoardSpec {
    int cols = 9, rows = 6;
    double step = .03;
    V point(int i) const { return {(i % cols) * step, (i / cols) * step, 0}; }
};
struct Frame {
    string id, path, hash, group, split, reason, method;
    bool enabled = true, cached = false;
    int w = 0, h = 0, depth = 0, channels = 0, orientation = 1;
    double sharp = 0, light = 0, area = 0;
    P center;
    vector<P> uv;
    std::set<int> excluded;
    bool active() const { return enabled && reason.empty() && !uv.empty(); }
};
struct Request {
    BoardSpec board;
    int detectedCols = 0, detectedRows = 0;
    vector<Frame> frames;
    int w = 0, h = 0;
    double zoom = 1;
    J options = J::object();
    fs::path root;
    // Display and reporting only. Never a solver input or part of the observation key.
    cv::Rect measurement;
};
string key(const Request &);
string digest(const string &);
} // namespace mono
