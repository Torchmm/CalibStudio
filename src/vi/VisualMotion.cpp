#include "time/LagSearch.hpp"
#include "rig/TargetPose.hpp"
#include "rig/RigGeometry.hpp"
#include "target/TargetRegistry.hpp"
#include "core/CalibrationService.hpp"
namespace studio {
using namespace mono;
namespace {
View kalibrTags(const cv::Mat &image, const Target &target) {
    // The Kalibr print has increasing row IDs upward. OpenCV emits tag
    // corners starting at the lower right on this layout.
    cv::Mat zoom;
    cv::resize(image, zoom, {}, 2, 2, cv::INTER_CUBIC);
    cv::aruco::DetectorParameters p;
    p.adaptiveThreshWinSizeMin = 3;
    p.adaptiveThreshWinSizeStep = 2;
    p.adaptiveThreshWinSizeMax = 17;
    p.cornerRefinementMethod = cv::aruco::CORNER_REFINE_NONE;
    vector<vector<cv::Point2f>> corners;
    vector<int> ids;
    cv::aruco::ArucoDetector(target.codes(), p).detectMarkers(zoom, corners, ids);
    std::set<int> used;
    View view;
    for (size_t i = 0; i < ids.size(); ++i) {
        int local = ids[i] - target.first;
        if (local < 0 || local >= target.cols * target.rows || !used.insert(local).second)
            return {};
        // Kalibr's adjoining black squares bias polygon vertices inward.
        // Refine on the native pixels with a window spanning the true saddle.
        for (auto &pt : corners[i])
            pt = (pt - cv::Point2f(.5f, .5f)) * .5f;
        auto initial = corners[i];
        cv::cornerSubPix(image, corners[i], {3, 3}, {-1, -1}, {3, 30, .001});
        if (cv::norm(initial, corners[i], cv::NORM_INF) > 4.)
            continue;
        int marker = (target.rows - 1 - local / target.cols) * target.cols + local % target.cols;
        for (int j = 0; j < 4; ++j) {
            int key = 4 * marker + (j + 2) % 4;
            auto xy = target.point(key) * (.001 * target.scale());
            auto px = corners[i][j];
            view.ids.push_back(key);
            view.p.emplace_back(px.x, px.y);
            view.x.emplace_back(xy.x, xy.y, target.offset * .001);
        }
    }
    return view;
}
// A plane induces a homography only after removing lens distortion.
View planeInliers(const View &v, const Camera &camera) {
    if (v.ids.size() < 12)
        return v;
    vector<V> rays(v.p.size());
    V axis{};
    for (size_t i = 0; i < rays.size(); i++) {
        if (!camera.ray(v.p[i], rays[i]))
            return {};
        axis += rays[i];
    }
    axis = cv::normalize(axis);
    V ex = cv::normalize(axis.cross(std::abs(axis[0]) < .8 ? V(1, 0, 0) : V(0, 1, 0)));
    V ey = axis.cross(ex);
    vector<P> world, pixel;
    for (size_t i = 0; i < rays.size(); i++) {
        auto r = rays[i];
        if (r.dot(axis) < .1)
            return v; // not covered by one tangent chart
        double scale = std::sqrt(camera.a[0] * camera.a[1]) / r.dot(axis);
        world.emplace_back(v.x[i][0], v.x[i][1]);
        pixel.emplace_back(scale * r.dot(ex), scale * r.dot(ey));
    }
    cv::Mat mask;
    if (cv::findHomography(world, pixel, cv::RANSAC, 1.0, mask).empty())
        return {};
    View in;
    for (size_t i = 0; i < rays.size(); ++i)
        if (mask.at<uchar>(int(i))) {
            in.ids.push_back(v.ids[i]);
            in.x.push_back(v.x[i]);
            in.p.push_back(v.p[i]);
        }
    if (in.ids.size() * 2 < v.ids.size())
        return {};
    return in;
}
View observe(const cv::Mat &image, const Target &target, bool kalibr) {
    if (kalibr)
        return kalibrTags(image, target);
    auto doc = detectTarget(target, image).data;
    if (doc.at("orientation_resolved") != true)
        return {};
    View v;
    for (auto &p : doc.at("points")) {
        auto &x = p.at("xyz_m"), &u = p.at("uv");
        v.ids.push_back(p.at("id"));
        v.x.emplace_back(x[0], x[1], x[2]);
        v.p.emplace_back(u[0], u[1]);
    }
    return v;
}
} // namespace
VisualMotion boardRates(const J &spec, const fs::path &base, Job &job) {
    if (!spec.at("fixed_board").get<bool>())
        throw std::invalid_argument("board must remain fixed");
    auto target = Target::parse(spec.at("target"));
    bool kalibr = spec.value("layout", "studio") == "kalibr";
    if (!target.coded() || (kalibr && target.kind != "aprilgrid") ||
        (!kalibr && spec.value("layout", "studio") != "studio"))
        throw std::invalid_argument("coded board and recognized layout required");
    auto &profile = spec.at("profile");
    auto k = loadCamera(profile);
    int w = profile.at("image_size")[0], h = profile.at("image_size")[1];
    auto file = base / fs::u8path(spec.at("timing").get<string>());
    std::ifstream timing(file);
    string line;
    if (!std::getline(timing, line) ||
        csvRow(line) != vector<string>{"sequence", "stamp_ns", "header_ns", "record_ns", "source", "path"})
        throw std::invalid_argument("camera timing.csv required");
    string meaning = spec.at("meaning");
    if (meaning != "mid" && meaning != "start" && meaning != "end")
        throw std::invalid_argument("unknown camera timestamp meaning");
    Ns exposure = spec.value("exposure_ns", Ns(0));
    if (meaning != "mid" && exposure <= 0)
        throw std::invalid_argument("positive exposure required");
    Ns offset = (meaning == "mid" ? 0 : meaning == "start" ? 1 : -1) * (exposure / 2 + exposure % 2);
    Ns maxGap = spec.value("max_gap_ns", Ns(100000000));
    double maxRms = spec.value("max_rms_px", 2.);
    VisualMotion result;
    std::optional<Ns> last;
    std::optional<Pose> previous;
    size_t count = 0;
    if (maxGap <= 0 || !(maxRms > 0 && std::isfinite(maxRms)))
        throw std::invalid_argument("invalid motion limits");
    struct Row {
        Ns time;
        string path;
        View view;
        string hash;
        vector<BoardFit> fits;
        size_t detected = 0;
    };
    while (timing) {
        vector<Row> batch;
        while (batch.size() < 16 && std::getline(timing, line)) {
            auto f = csvRow(line);
            if (f.size() != 6 || f[0] != std::to_string(count))
                throw std::invalid_argument("invalid camera timing row");
            job.check("检测板姿态 " + std::to_string(++count));
            if (f[4] != "header" || f[1] != f[2])
                throw std::invalid_argument("camera acquisition stamp required");
            Ns t = addNs(parseTime(f[1]), offset);
            if ((!batch.empty() && t <= batch.back().time) || (last && t <= *last))
                throw std::invalid_argument("nonmonotonic camera time");
            auto name = fs::u8path(f[5]);
            if (name.empty() || name.filename() != name)
                throw std::invalid_argument("camera filename required");
            batch.push_back({t, f[5]});
        }
        if (batch.empty())
            break;
        cv::parallel_for_(cv::Range(0, int(batch.size())), [&](const cv::Range &range) {
            for (int i = range.start; i < range.end; ++i) {
                if (job.cancel)
                    return;
                auto &row = batch[i];
                auto raw = bytes(file.parent_path() / fs::u8path(row.path));
                if (raw.empty())
                    throw std::invalid_argument("missing camera image");
                auto image = cv::imdecode(cv::Mat(1, int(raw.size()), CV_8U, raw.data()),
                                          cv::IMREAD_GRAYSCALE | cv::IMREAD_IGNORE_ORIENTATION);
                if (image.size() != cv::Size(w, h))
                    throw std::invalid_argument("camera profile image size mismatch");
                auto rawView = observe(image, target, kalibr);
                row.detected = rawView.ids.size();
                row.view = planeInliers(rawView, k);
                row.hash = digest(raw);
                Job local;
                if (row.view.ids.size() >= 12)
                    row.fits = estimateBoardPose(k, w, h, row.view, local);
            }
        });
        job.check();
        for (auto &[t, path, view, hash, fits, detected] : batch) {
            J frame = {{"sequence", result.frames.size()},
                       {"time_ns", t},
                       {"path", path},
                       {"sha256", hash},
                       {"detected", detected},
                       {"points", view.ids.size()}};
            for (size_t i = 0; i < view.ids.size(); i++) {
                auto x = view.x[i];
                auto p = view.p[i];
                frame["observations"].push_back({view.ids[i], x[0], x[1], x[2], p.x, p.y});
            }
            for (auto &fit : fits)
                frame["candidate_rms_px"].push_back(fit.rms);
            if (fits.empty() || fits[0].rms > maxRms ||
                (fits.size() > 1 && fits[1].rms - fits[0].rms <= .02)) {
                frame["reason"] = fits.empty()           ? "insufficient_observations"
                                  : fits[0].rms > maxRms ? "high_reprojection_error"
                                                         : "ambiguous_pose";
                previous.reset();
            } else {
                auto pose = fits.front().pose;
                frame["T_camera_board"] = rig::matrix(pose);
                frame["rms_px"] = fits[0].rms;
                if (previous && subtractNs(t, *last) <= maxGap) {
                    auto angle = rig::logRotation(previous->rot() * pose.rot().t());
                    if (cv::norm(angle) < CV_PI * .8)
                        result.rates.push_back({*last, t, angle / secondsSince(t, *last)});
                }
                previous = pose;
            }
            last = t;
            result.frames.push_back(std::move(frame));
        }
    }
    return result;
}
} // namespace studio
