#include "Coach.hpp"
#include "target/KalibrGrid.hpp"
#include "li/Deskewer.hpp"
namespace studio::capture {
Coach::Coach(const J &cfg) {
    auto options = cfg.value("coach", J::object());
    automatic = options.value("automatic", true);
    if (options.contains("target"))
        board = Target::parse(options.at("target"));
    auto layout = options.value("layout", "studio");
    kalibr = layout == "kalibr";
    if ((kalibr && (!board || board->kind != "aprilgrid")) || (!kalibr && layout != "studio"))
        throw std::invalid_argument("Kalibr layout requires an AprilGrid");
    for (auto &c : cfg.at("channels"))
        data[c.at("id").get<string>()].spec = c;
}
void Coach::mark(const string &id, int index) {
    auto &h = data.at(id);
    h.manual.insert(index);
    h.selected.insert(index);
}
void Coach::image(const string &id, int index, int segment, Ns time, const cv::Mat &input, bool select,
                  bool deviceTime) {
    auto &h = data.at(id);
    h.images++;
    h.deviceTime &= deviceTime;
    if (!board || input.empty())
        return;
    cv::Mat frame = input;
    if (input.depth() == CV_16U)
        input.convertTo(frame, CV_8U, 1. / 256.);
    if (frame.cols > 1200)
        cv::resize(frame, frame, {}, 1200. / frame.cols, 1200. / frame.cols, cv::INTER_AREA);
    J found;
    if (kalibr) {
        cv::Mat gray = frame;
        if (frame.channels() > 1)
            cv::cvtColor(frame, gray, cv::COLOR_BGR2GRAY);
        auto view = kalibrTags(gray, *board);
        if (view.p.size() < 8)
            return;
        vector<cv::Point2f> edges, hull;
        for (size_t i = 0; i < view.p.size(); i++) {
            auto p = view.p[i];
            auto x = view.x[i];
            edges.emplace_back(float(p.x), float(p.y));
            found["points"].push_back({{"uv", {p.x, p.y}}, {"xyz_m", {x[0], x[1], x[2]}}});
        }
        cv::convexHull(edges, hull);
        found["area_fraction"] = cv::contourArea(hull) / frame.total();
    } else
        found = detectTarget(*board, frame).data;
    auto &points = found.at("points");
    if (points.size() < 8 || found.value("area_fraction", 0.) < .005)
        return;
    vector<cv::Point2f> xy, pixels;
    std::set<int> cells;
    for (auto &row : points) {
        auto &p = row.at("uv"), &x = row.at("xyz_m");
        double u = p.at(0).get<double>() / frame.cols, v = p.at(1).get<double>() / frame.rows;
        pixels.emplace_back(float(u), float(v));
        xy.emplace_back(x.at(0).get<float>(), x.at(1).get<float>());
        cells.insert(int(v * 6) * 8 + int(u * 8));
    }
    auto H = cv::findHomography(xy, pixels, 0);
    if (H.empty() || !cv::checkRange(H))
        return;
    auto extent = board->extent();
    // All features are image footprint descriptors, not recovered calibration parameters.
    double a = H.at<double>(1, 0), b = H.at<double>(0, 0), angle = atan2(a, b);
    cv::Point2d center;
    for (auto &p : pixels)
        center += cv::Point2d(p);
    center *= 1. / pixels.size();
    std::array<double, 7> feature = {center.x,
                                     center.y,
                                     std::sqrt(found.at("area_fraction").get<double>()),
                                     .15 * std::cos(2 * angle),
                                     .15 * std::sin(2 * angle),
                                     H.at<double>(2, 0) * extent.width * .001,
                                     H.at<double>(2, 1) * extent.height * .001};
    bool novel = true;
    for (auto &v : h.views) {
        double ss = 0;
        for (int k = 0; k < 7; k++)
            ss += std::pow(feature[k] - v[k], 2);
        if (ss < .0081) {
            novel = false;
            break;
        }
    }
    h.seen.push_back({segment, time});
    h.detected++;
    size_t old = h.cells.size();
    h.cells.insert(cells.begin(), cells.end());
    if (novel || h.cells.size() > old) {
        h.views.push_back(feature);
        if (select)
            h.selected.insert(index);
    }
}
void Coach::inertial(const string &id, V w) {
    auto &h = data.at(id);
    h.axes++;
    h.peak = std::max(h.peak, norm(w));
    if (norm(w) < .04)
        h.still++;
    for (int i = 0; i < 3; i++) {
        h.low[i] = std::min(w[i], h.low[i]);
        h.high[i] = std::max(w[i], h.high[i]);
    }
}
void Coach::geometry(const string &id, const vector<V> &cloud) {
    auto &h = data.at(id);
    h.scans++;
    li::SurfelMap map({.4, .8});
    int i = 0;
    for (auto &p : cloud)
        if (norm(p) > .2 && norm(p) < 300)
            map.insert((i++) % 2, p);
    map.finish();
    R moments = R::zeros();
    int n = 0;
    auto &best = map.levels.front().patches.size() > map.levels.back().patches.size() ? map.levels.front()
                                                                                      : map.levels.back();
    for (auto &[key, s] : best.patches) {
        moments += s.normal * s.normal.t();
        n++;
    }
    V eig;
    cv::eigen(moments, eig);
    h.rich = n >= 12 ? eig[2] / std::max(eig[0], 1.e-9) : 0.;
}
void Coach::gap(const string &id) {
    data.at(id).gaps++;
}
J Coach::summary() const {
    J rows = J::object(), selected = J::object(), pairs = J::array(), hints = J::array();
    for (auto &[key, h] : data) {
        J d = {{"gaps", h.gaps}};
        if (h.gaps)
            hints.push_back(key + "  检查掉线与采样间隔");
        auto kind = h.spec.at("kind");
        if (kind == "image") {
            selected[key] = h.selected;
            d.update(J{{"tested", h.images},
                       {"detected", h.detected},
                       {"distinct", h.views.size()},
                       {"coverage_cells", h.cells},
                       {"coverage", h.cells.size() / 48.},
                       {"manual", h.manual}});
            if (board && h.cells.size() < 30)
                hints.push_back(key + "  增加边缘和角落覆盖");
            if (board && h.views.size() < 12)
                hints.push_back(key + "  改变距离、倾斜与旋转角度");
            for (auto &[name, k] : data)
                if (name > key && k.spec.at("kind") == "image") {
                    bool same = h.deviceTime && k.deviceTime && h.spec.value("clock", "") != "unknown" &&
                                !h.spec.value("clock", "").empty() &&
                                h.spec.at("clock") == k.spec.value("clock", "") &&
                                h.spec.at("clock") != "host";
                    int common = 0;
                    if (same) {
                        size_t i = 0, j = 0;
                        while (i < h.seen.size() && j < k.seen.size()) {
                            auto &a = h.seen[i], &b = k.seen[j];
                            if (a.segment != b.segment) {
                                a.segment < b.segment ? ++i : ++j;
                                continue;
                            }
                            double delta = secondsSince(a.time, b.time);
                            if (std::abs(delta) < .025) {
                                common++;
                                i++;
                                j++;
                            } else
                                delta < 0 ? ++i : ++j;
                        }
                    }
                    pairs.push_back({{"a", key}, {"b", name}, {"together", same ? J(common) : J(nullptr)}});
                    if (board && common < 5)
                        hints.push_back(key + " / " + name +
                                        (same ? "  补采同板共视或桥接相机" : "  先核对时钟域"));
                }
        } else if (kind == "imu") {
            J missing = J::array();
            for (int i = 0; i < 3; i++)
                if (h.low[i] > -.2 || h.high[i] < .2)
                    missing.push_back(string(1, "XYZ"[i]));
            d.update(J{{"sampled", h.axes},
                       {"peak_rad_s", h.peak},
                       {"quiet_samples", h.still},
                       {"weak_axes", missing}});
            if (!missing.empty())
                hints.push_back(key + "  补正反变速旋转 " + missing.dump());
            if (h.still < 5)
                hints.push_back(key + "  补采静止起止段");
        } else {
            d["scans"] = h.scans;
            d["normal_ratio"] = h.rich;
            if (h.rich < .03)
                hints.push_back(key + "  移向多面交角，避开平行墙");
        }
        rows[key] = d;
    }
    return {{"channels", rows},
            {"selected", selected},
            {"bridges", pairs},
            {"hints", hints},
            {"layout", kalibr ? "kalibr" : "studio"},
            {"target", bool(board)},
            {"automatic", automatic},
            {"raw_retained", true},
            {"verified", false}};
}
} // namespace studio::capture
