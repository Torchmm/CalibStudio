#include "FeatureTracks.hpp"
#include "core/CalibrationService.hpp"
#include "target/Detect.hpp"
#include <opencv2/video/tracking.hpp>
#include <opencv2/imgcodecs.hpp>
namespace studio::lvi {
using rig::require;
namespace {
using Pixels = vector<cv::Point2f>;
void transport(const cv::Mat &a, const cv::Mat &b, Pixels &points, vector<int> &ids) {
    if (points.empty())
        return;
    Pixels next, back;
    vector<uchar> ok, reversed;
    vector<float> err;
    cv::calcOpticalFlowPyrLK(a, b, points, next, ok, err, {21, 21}, 3);
    cv::calcOpticalFlowPyrLK(b, a, next, back, reversed, err, {21, 21}, 3);
    size_t written = 0;
    for (size_t i = 0; i < points.size(); i++) {
        auto p = next[i];
        if (!ok[i] || !reversed[i] || p.x < 5 || p.y < 5 || p.x >= b.cols - 5 || p.y >= b.rows - 5 ||
            norm(points[i] - back[i]) > .8)
            continue;
        // A reversible jump between repeated structures is still possible.
        // Compare local brightness-normalized patches without using a predicted pixel.
        cv::Mat patchA, patchB, similarity;
        cv::getRectSubPix(a, {11, 11}, points[i], patchA);
        cv::getRectSubPix(b, {11, 11}, p, patchB);
        cv::matchTemplate(patchA, patchB, similarity, cv::TM_CCOEFF_NORMED);
        if (!(similarity.at<float>(0, 0) > .82f))
            continue;
        points[written] = p;
        ids[written++] = ids[i];
    }
    points.resize(written);
    ids.resize(written);
}
void replenish(const cv::Mat &image, Pixels &points, vector<int> &ids, int &serial) {
    int w = image.cols, h = image.rows;
    cv::Mat mask(image.size(), CV_8U, cv::Scalar(255));
    for (auto &x : points)
        cv::circle(mask, x, 12, cv::Scalar(0), -1);
    for (int i = 0; i < 6; i++)
        for (int j = 0; j < 4; j++) {
            cv::Rect r(i * w / 6, j * h / 4, (i + 1) * w / 6 - i * w / 6, (j + 1) * h / 4 - j * h / 4);
            int room = 7;
            for (cv::Point2f p : points)
                if (r.contains(cv::Point(p)))
                    room--;
            if (room <= 0)
                continue;
            Pixels corners;
            cv::goodFeaturesToTrack(image(r), corners, room, .02, 14, mask(r), 5);
            for (auto &p : corners) {
                points.emplace_back(p.x + r.x, p.y + r.y);
                ids.push_back(++serial);
            }
        }
}
} // namespace
Tracks trackImages(const J &spec, const fs::path &base, Ns first, Ns last, Job &job) {
    auto k = loadCamera(spec.at("profile"));
    auto &size = spec.at("profile").at("image_size");
    auto table = base / fs::u8path(spec.at("timing").get<string>());
    std::ifstream in(table);
    string line;
    require(std::getline(in, line) && csvRow(line) == vector<string>{"sequence", "stamp_ns", "header_ns",
                                                                     "record_ns", "source", "path"},
            "camera timing.csv required");
    string meaning = spec.at("meaning");
    Ns duration = spec.value("exposure_ns", Ns(0));
    require(meaning == "mid" || ((meaning == "start" || meaning == "end") && duration > 0),
            "invalid exposure time convention");
    Ns correction = meaning == "mid" ? 0 : (meaning == "start" ? 1 : -1) * (duration / 2 + duration % 2);
    Tracks result;
    int seq = -1, serial = 0;
    cv::Mat previous;
    Pixels previousPoints;
    vector<int> previousIds;
    std::optional<Ns> lastTime;
    while (std::getline(in, line)) {
        auto row = csvRow(line);
        ++seq;
        require(row.size() == 6 && row[0] == std::to_string(seq) && row[1] == row[2] && row[4] == "header",
                "invalid camera time or sequence");
        Ns stamp = addNs(parseTime(row[1]), correction);
        require(!lastTime || *lastTime < stamp, "split camera clock restarts");
        auto gap = lastTime ? subtractNs(stamp, *lastTime) : 0;
        lastTime = stamp;
        if (stamp < first || stamp > last)
            continue;
        job.check("双向光流跟踪 " + std::to_string(seq));
        auto file = fs::u8path(row[5]);
        require(file.filename() == file && !file.empty(), "invalid image path");
        auto data = bytes(table.parent_path() / file);
        require(!data.empty(), "missing natural image");
        auto frame = cv::imdecode(cv::Mat(1, int(data.size()), CV_8U, data.data()),
                                  cv::IMREAD_GRAYSCALE | cv::IMREAD_IGNORE_ORIENTATION);
        require(!frame.empty() && frame.cols == size[0] && frame.rows == size[1], "image size mismatch");
        if (gap > spec.value("max_gap_ns", Ns(150000000)))
            previous.release();
        bool held = !previous.empty() && seq % 11 == 5;
        Pixels points;
        vector<int> ids;
        if (!previous.empty()) {
            points = previousPoints;
            ids = previousIds;
            transport(previous, frame, points, ids);
        }
        if (!held) {
            replenish(frame, points, ids, serial);
            previous = frame;
            previousPoints = points;
            previousIds = ids;
        }
        int id = int(result.frames.size());
        for (size_t i = 0; i < points.size(); i++) {
            V v;
            P pixel = points[i];
            if (k.ray(pixel, v))
                result.observations[ids[i]].push_back({pixel, v / norm(v), id, held});
        }
        result.frames.push_back({{"sequence", seq},
                                 {"time_ns", stamp},
                                 {"path", row[5]},
                                 {"sha256", digest(data)},
                                 {"held", held},
                                 {"observations", J::array()}});
    }
    require(result.frames.size() >= 32, "insufficient common camera frames");
    require(serial >= 32, "weak texture or no detectable features");
    return result;
}
} // namespace studio::lvi
