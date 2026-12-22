#include "LcChecks.hpp"
#include "lc/Projection.hpp"
#include "core/CalibrationService.hpp"
#include "io/PublishDirectory.hpp"
#include <sstream>
namespace studio::lc {
using rig::require;
namespace {
struct Stats {
    vector<double> values;
    J report() const {
        if (values.empty())
            return {{"count", 0}, {"rms", nullptr}, {"p95", nullptr}, {"median", nullptr}};
        double s = 0;
        for (double v : values)
            s += v * v;
        return {{"count", values.size()},
                {"rms", sqrt(s / values.size())},
                {"median", rig::quantile(values, .5)},
                {"p95", rig::quantile(values, .95)}};
    }
};
using Segment = std::pair<P, P>;
vector<Segment> boundary(const Pair &g, cv::Size2d size, Camera k, cv::Size frame) {
    auto r = rig::decode(g.row->at("camera").at("T_C_B")).rot();
    vector<Segment> edges;
    for (int side = 0; side < 4; side++) {
        std::optional<P> last;
        for (int j = 0; j <= 80; j++) {
            double f = j / 80. - .5, t = side % 2 ? .5 : -.5;
            auto p = g.cC + r * V((side < 2 ? t : f) * size.width, (side < 2 ? f : t) * size.height, 0.);
            P u;
            V ray;
            if (!k.project(p, u) || u.x < 0 || u.y < 0 || u.x >= frame.width || u.y >= frame.height ||
                !k.ray(u, ray) || norm(cv::normalize(p) - cv::normalize(ray)) > 1.e-6) {
                last.reset();
                continue;
            }
            if (last && norm(u - *last) > 1.e-9)
                edges.emplace_back(*last, u);
            last = u;
        }
    }
    return edges;
}
double distance(P x, const vector<Segment> &segments) {
    double d = 1e9;
    for (auto &[a, b] : segments) {
        auto v = b - a;
        double t = std::clamp((x - a).dot(v) / v.dot(v), 0., 1.);
        d = std::min(d, norm(x - a - t * v));
    }
    return d;
}
std::set<size_t> rim(const Pair &g, const J &ids) {
    // Select the measured outline in lidar coordinates before testing its image correspondence.
    V x = cv::normalize(g.nL.cross(abs(g.nL[0]) < .9 ? V(1, 0, 0) : V(0, 1, 0))), y = g.nL.cross(x);
    vector<cv::Point2f> p, hull;
    for (auto &v : g.row->at("inliers")) {
        auto a = vec(v);
        p.emplace_back(float(x.dot(a)), float(y.dot(a)));
    }
    cv::convexHull(p, hull);
    std::set<size_t> result;
    for (size_t i = 0; i < p.size(); i++)
        if (cv::pointPolygonTest(hull, p[i], true) <= .012)
            result.insert(ids.at(i).get<size_t>());
    return result;
}
string value(const J &v) {
    return v.is_number() ? v.dump() : "";
}
string quoted(const string &s) {
    string r = "\"";
    for (char c : s) {
        if (c == '"')
            r += '"';
        r += c;
    }
    return r + '"';
}
} // namespace
J readCheck(const fs::path &dir) {
    auto r = load(dir);
    require(r.at("task") == "lc_check", "expected LC validation");
    for (auto &[name, hash] : r.at("files").items()) {
        require(fs::u8path(name).filename() == fs::u8path(name) &&
                    digest(bytes(dir / fs::u8path(name))) == hash,
                "damaged LC output");
    }
    return r;
}
J check(const J &doc, const J &sol, const fs::path &dest, Job &job) {
    require(sol.at("task") == "lc_solve" && sol.at("source_digest") == digest(doc.dump()),
            "solution and extraction differ");
    auto pose = rig::decode(sol.at("T_C_L"));
    auto R = pose.rot();
    auto t = pose.t();
    double h = sol.at("surface").at("signed_offset_mm").get<double>() * .001;
    auto &cfg = doc.at("request");
    auto k = loadCamera(cfg.at("profile"));
    auto base = fs::u8path(doc.at("input_root").get<string>());
    auto fit = sol.at("fit_ids").get<std::set<string>>();
    auto size = cv::Size2d(doc.at("extent_m")[0], doc.at("extent_m")[1]);
    require(!dest.filename().empty() && !fs::exists(dest), "new LC output required");
    auto tmp = dest;
    tmp += ".tmp-" + std::to_string(cv::getTickCount());
    require(fs::create_directories(tmp), "cannot stage LC report");
    try {
        J rows = J::array(), files = J::object(), holdout = J::array();
        Stats plane[2], outline[2];
        std::ostringstream csv;
        csv << "id,split,status,assisted,visible_board_points,point_plane_rms_mm,outline_median_px,outline_"
               "p95_px\n";
        bool assisted = sol.at("assisted");
        for (size_t i = 0; i < doc.at("groups").size(); i++) {
            auto &g = doc.at("groups").at(i);
            string id = g.at("id");
            job.check("复核投影 " + id);
            bool held = g.at("split") == "holdout";
            require(!held || !fit.count(id), "held-out pose used in solution");
            J row = {{"id", id},
                     {"split", g.at("split")},
                     {"status", g.at("reason")},
                     {"assisted", g.contains("lidar") && g.at("lidar").at("assisted") == true}};
            assisted |= row.at("assisted").get<bool>();
            Stats e, b;
            if (g.contains("inliers")) {
                auto group = pair(g);
                auto &l = g.at("lidar");
                auto &ids = l.at("candidates").at(l.at("selected").get<size_t>()).at("inlier_rows");
                auto edge = rim(group, ids);
                std::set<size_t> board = ids.get<std::set<size_t>>();
                auto cloud = base / fs::u8path(g.at("cloud").get<string>()),
                     imagePath = base / fs::u8path(g.at("image").get<string>());
                require(digest(bytes(cloud)) == g.at("cloud_sha256") &&
                            digest(bytes(imagePath)) == g.at("image_sha256"),
                        "source content changed");
                auto img = image(imagePath);
                if (img.channels() == 1)
                    cv::cvtColor(img, img, cv::COLOR_GRAY2BGR);
                auto segments = boundary(group, size, k, img.size());
                J spec = cfg.at("groups")[i].value("reader", J{{"format", "pcd"}});
                spec["id"] = id;
                decodeCloud(spec, cloud, job, [&](ScanInput &&scan) {
                    vector<V> points;
                    points.reserve(scan.points.size());
                    for (auto &p : scan.points)
                        points.push_back(R * p.xyz + t);
                    auto view = project(k, img.size(), points, job);
                    row["visibility"] = view.stats;
                    for (auto &hit : view.visible) {
                        bool on = board.count(hit.index) != 0;
                        if (on) {
                            e.values.push_back(1000 *
                                               std::abs(group.nC.dot(points[hit.index]) + group.dC - h));
                            if (edge.count(hit.index) && !segments.empty())
                                b.values.push_back(distance(hit.uv, segments));
                        }
                        double f = std::min(1., hit.depth / 10.);
                        cv::circle(img, hit.uv, on ? 2 : 1,
                                   on ? cv::Scalar(42, 183, 255) : cv::Scalar(255 * f, 190, 80 * (1 - f)),
                                   -1);
                    }
                });
                for (auto &[a, z] : segments)
                    cv::line(img, a, z, {255, 85, 218}, 2, cv::LINE_AA);
                string name = "projection-" + std::to_string(i) + ".png";
                saveImage(tmp / name, img);
                files[name] = digest(bytes(tmp / name));
                row["overlay"] = name;
                row["status"] = e.values.empty() ? "no_visible_board"
                                : held           ? "held_out"
                                : fit.count(id)  ? "used"
                                                 : "rejected";
                if ((held || fit.count(id)) && !e.values.empty()) {
                    if (held)
                        holdout.push_back(id);
                    auto &v = plane[held].values;
                    v.insert(v.end(), e.values.begin(), e.values.end());
                    auto &w = outline[held].values;
                    w.insert(w.end(), b.values.begin(), b.values.end());
                }
            }
            row["point_plane_mm"] = e.report();
            row["outline_px"] = b.report();
            csv << quoted(id) << "," << g.at("split").get<string>() << "," << row.at("status").get<string>()
                << "," << row.at("assisted") << "," << e.values.size() << ","
                << value(row["point_plane_mm"]["rms"]) << "," << value(row["outline_px"]["median"]) << ","
                << value(row["outline_px"]["p95"]) << "\n";
            rows.push_back(std::move(row));
        }
        writeFile(tmp / "planes.csv", csv.str());
        files["planes.csv"] = digest(csv.str());
        J r = sol;
        r["task"] = "lc_check";
        r["groups"] = std::move(rows);
        r["holdout_ids"] = holdout;
        r["files"] = files;
        r["assisted"] = assisted;
        r["model"] = cfg.at("profile").at("model");
        r["request"] = cfg;
        for (int i = 0; i < 2; i++)
            r[i ? "holdout" : "fit"] = {{"point_plane_mm", plane[i].report()},
                                        {"outline_px", outline[i].report()}};
        auto raw = r.dump();
        writeFile(tmp / "lc.json", raw);
        writeFile(tmp / "lc.sha256", digest(raw));
        require(readCheck(tmp) == r, "LC readback failed");
        publishDirectory(tmp, dest, job);
        return r;
    } catch (...) {
        std::error_code ec;
        fs::remove_all(tmp, ec);
        throw;
    }
}
} // namespace studio::lc
