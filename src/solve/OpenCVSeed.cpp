#include "Solver.hpp"
namespace mono {
View view(const Frame &f, BoardSpec b, int fold) {
    if (b.cols < 3 || b.rows < 3 || b.cols > 100 || b.rows > 100 || f.uv.size() != size_t(b.cols * b.rows))
        throw std::invalid_argument("board observation count mismatch: " + f.id);
    View v;
    v.id = f.id;
    for (int i = 0; i < int(f.uv.size()); i++)
        if (!f.excluded.count(i) && (fold < 0 || (i % b.cols + i / b.cols) % 2 == fold)) {
            v.ids.push_back(i);
            v.x.push_back(b.point(i));
            v.p.push_back(f.uv[i]);
        }
    return v;
}
Views training(const Request &r) {
    if (r.detectedCols && (r.detectedCols != r.board.cols || r.detectedRows != r.board.rows))
        throw std::invalid_argument("redetection required for new board topology");
    Views out;
    std::set<string> groups;
    for (auto &f : r.frames)
        if (f.active() && f.split == "fit") {
            auto v = view(f, r.board);
            if (v.p.size() < 6)
                throw std::invalid_argument("few points " + f.id);
            auto edge = v.x[1] - v.x[0];
            if (std::none_of(v.x.begin() + 2, v.x.end(), [&](V x) {
                    return norm(edge.cross(x - v.x[0])) > 1e-8 * r.board.step * r.board.step;
                }))
                throw std::invalid_argument("collinear corners " + f.id);
            out.push_back(v);
            groups.insert(f.group);
        }
    if (out.size() < 6)
        throw std::invalid_argument("need six fit views");
    return out;
}
double score(const Seed &s, const Views &views, double h) {
    double e = 0;
    int n = 0;
    for (size_t i = 0; i < views.size(); i++) {
        auto &v = views[i];
        auto pose = s.poses.at(i);
        auto r = pose.rot();
        for (size_t j = 0; j < v.p.size(); j++) {
            P p;
            if (!s.k.project(r * v.x[j] + pose.t(), p))
                return INFINITY;
            double d = norm(p - v.p[j]);
            e += h > 0 && d > h ? h * (2 * d - h) : d * d;
            n++;
        }
    }
    return n ? sqrt(e / n) : INFINITY;
}
Seed opencvSeed(const Views &views, int m, const Request &r, Job &job, J &log) {
    if (views.size() < 6)
        throw std::invalid_argument("need six views");
    vector<vector<cv::Point3f>> x;
    vector<vector<cv::Point2f>> y;
    for (auto &v : views) {
        x.emplace_back();
        for (auto p : v.x)
            x.back().emplace_back(float(p[0]), float(p[1]), float(p[2]));
        y.emplace_back(v.p.begin(), v.p.end());
    }
    cv::Size sz(r.w, r.h);
    using namespace cv::fisheye;
    for (double scale : {0., .34, .48, .7, 1.}) {
        job.check();
        try {
            double f = scale * std::max(r.w, r.h);
            cv::Mat K = (cv::Mat_<double>(3, 3) << f, 0, (r.w - 1) * .5, 0, f, (r.h - 1) * .5, 0, 0, 1),
                    D = cv::Mat::zeros(m ? 4 : 5, 1, CV_64F);
            vector<V> rv, tv;
            int flags = m ? CALIB_FIX_SKEW | CALIB_RECOMPUTE_EXTRINSIC | CALIB_CHECK_COND
                          : (r.options.value("estimate_k3_radtan", true) ? 0 : cv::CALIB_FIX_K3);
            if (!m)
                cv::calibrateCamera(x, y, sz, K, D, rv, tv, flags | cv::CALIB_USE_LU);
            else {
                if (scale) {
                    flags |= CALIB_USE_INTRINSIC_GUESS;
                    calibrate(x, y, sz, K, D, rv, tv, flags | CALIB_FIX_K3 | CALIB_FIX_K4);
                }
                calibrate(x, y, sz, K, D, rv, tv, flags);
            }
            Seed s;
            s.k.m = m;
            s.source = m ? "OpenCV fisheye" : "OpenCV RadTan";
            s.k.a = {K.at<double>(0, 0), K.at<double>(1, 1), K.at<double>(0, 2), K.at<double>(1, 2)};
            for (int i = 4; i < s.k.count(); i++)
                s.k.a[i] = D.at<double>(i - 4);
            for (size_t i = 0; i < rv.size(); i++)
                s.poses.emplace_back(rv[i], tv[i]);
            double rms = score(s, views);
            log.push_back({{"source", s.source},
                           {"flags", flags},
                           {"scale", scale},
                           {"parameters", s.k.params()},
                           {"rms_px", rms}});
            if (std::isfinite(rms) && rms < .1 * r.w)
                return s;
        } catch (const cv::Exception &e) {
            log.push_back({{"error", e.what()}, {"scale", scale}});
        }
        if (!m)
            break;
    }
    throw std::runtime_error("OpenCV initialization failed");
}
} // namespace mono
