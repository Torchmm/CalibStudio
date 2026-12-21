#include "Metrics.hpp"
#include <limits>
namespace mono {
J stats(vector<double> x) {
    size_t n = x.size();
    J j = {{"points", n}, {"rms_px", nullptr}, {"median", nullptr}, {"p95", nullptr}, {"max", nullptr}};
    if (!n) {
        j["reason"] = "no valid samples";
        return j;
    }
    std::sort(x.begin(), x.end());
    double q = 0;
    for (double e : x)
        q += e * e;
    j["rms_px"] = sqrt(q / n);
    j["median"] = (x[(n - 1) / 2] + x[n / 2]) * .5;
    j["p95"] = x[size_t(ceil(.95 * n)) - 1];
    j["max"] = x.back();
    return j;
}
cv::Rect parseRegion(const J &a, int width, int height) {
    if (!a.is_array() || a.size() != 4)
        throw std::invalid_argument("measurement_roi requires [x,y,width,height]");
    for (const auto &x : a)
        if (!x.is_number_integer() || x < 0 || x.get<double>() > std::numeric_limits<int>::max())
            throw std::invalid_argument("measurement_roi requires nonnegative integer pixels");
    cv::Rect b(a[0], a[1], a[2], a[3]);
    if (b.empty() || width <= 0 || height <= 0 || b.x > width - b.width || b.y > height - b.height)
        throw std::invalid_argument("measurement_roi empty or outside original image");
    return b;
}
J regionBounds(cv::Rect b) {
    return {b.x, b.y, b.width, b.height};
}
J regionStats(const Request &r, const std::map<string, Eval> &results) {
    auto bounds = regionBounds(r.measurement);
    cv::Rect2d b = parseRegion(bounds, r.w, r.h);
    J report = {{"xywh", bounds}, {"coordinates", "observed raw px, half-open"}, {"diagnostic_only", true}};
    for (auto &[part, e] : results) {
        std::set<string> frames;
        vector<double> errors;
        size_t input = 0;
        for (auto &p : e.points) {
            if (!b.contains(p.obs))
                continue;
            ++input;
            if (!p.valid)
                continue;
            double error = norm(p.pred - p.obs);
            if (std::isfinite(error)) {
                errors.push_back(error);
                frames.insert(p.id);
            }
        }
        auto &s = report[part];
        s = stats(errors);
        s["input"] = input;
        s["invalid"] = input - errors.size();
        s["frames"] = frames;
    }
    return report;
}
double radius(const Request &r, P p) {
    double circle = r.options.value("circle_radius", 0.);
    P d = p - P((r.w - 1) * .5, (r.h - 1) * .5);
    return circle > 0 ? norm(d) / circle : std::max(2 * abs(d.x) / r.w, 2 * abs(d.y) / r.h);
}
static int cell(const Request &r, P p) {
    return int(p.x * 10 / r.w) + 10 * int(p.y * 6 / r.h);
}
J coverage(const Request &r) {
    std::set<string> ids[60];
    int n[60] = {};
    std::set<int> sectors;
    for (auto &f : r.frames)
        if (f.active() && f.split == "fit")
            for (int i = 0; i < int(f.uv.size()); i++) {
                auto p = f.uv[i];
                if (f.excluded.count(i) || radius(r, p) > 1)
                    continue;
                int c = cell(r, p);
                if (c < 0 || c >= 60)
                    continue;
                ids[c].insert(f.id);
                n[c]++;
                if (radius(r, p) >= .8)
                    sectors.insert(int((atan2(p.y - r.h * .5, p.x - r.w * .5) + CV_PI) * 4 / CV_PI) % 8);
            }
    J cells = J::array();
    int used = 0, total = 0;
    for (int i = 0; i < 60; i++) {
        bool valid = radius(r, {(i % 10 + .5) * r.w / 10, (i / 10 + .5) * r.h / 6}) <= 1;
        if (valid) {
            total++;
            used += !ids[i].empty();
        }
        cells.push_back({{"valid", valid}, {"frames", ids[i]}, {"points", n[i]}});
    }
    return {{"cells", cells},
            {"valid_cells", total},
            {"fraction", total ? double(used) / total : 0},
            {"edge_sectors_of_8", sectors}};
}
Eval evaluate(const Seed &s, const Request &r, string split, Job &job) {
    Eval out;
    size_t fit = 0;
    vector<double> errors, edge, radial[5], grid[60];
    double angle = 0;
    J frames = J::object(), fail = J::array();
    for (auto &f : r.frames)
        if (f.active() && f.split == split) {
            vector<double> local;
            for (int fold = split == "fit" ? -1 : 0; fold < 2; fold++) {
                job.check();
                Pose pose;
                bool ok = true;
                if (fold < 0)
                    pose = s.poses.at(fit++);
                else {
                    auto subset = view(f, r.board, fold);
                    ok = boardPose(subset, s.k, pose);
                    if (ok) {
                        Seed t{s.k, {pose}};
                        J l;
                        ok = refine(t, {subset}, 0, r, job, l);
                        pose = t.poses.front();
                    }
                    if (!ok)
                        fail.push_back({f.id, fold, "pose unavailable"});
                }
                if (ok)
                    out.poses[{f.id, fold}] = pose;
                auto v = view(f, r.board, fold < 0 ? -1 : 1 - fold);
                auto rot = pose.rot();
                for (size_t i = 0; i < v.p.size(); i++) {
                    P p = v.p[i], q;
                    V ray;
                    double rad = radius(r, p);
                    auto d = rot * v.x[i] + pose.t();
                    bool good = ok && s.k.project(d, q) && s.k.ray(q, ray) &&
                                norm(cv::normalize(d) - ray) < 1e-5 && rad <= 1;
                    out.points.push_back({f.id, v.ids[i], fold, p, q, good, rad});
                    if (!good)
                        continue;
                    angle = std::max(angle, atan2(hypot(ray[0], ray[1]), ray[2]) * 180 / CV_PI);
                    double e = norm(q - p);
                    errors.push_back(e);
                    local.push_back(e);
                    if (rad >= .8)
                        edge.push_back(e);
                    radial[std::min(4, int(rad * 5))].push_back(e);
                    int c = cell(r, p);
                    if (c >= 0 && c < 60)
                        grid[c].push_back(e);
                }
                if (fold < 0)
                    break;
            }
            frames[f.id] = stats(local);
        }
    auto &j = out.summary;
    j = stats(errors);
    j["frames"] = frames;
    j["edge"] = stats(edge);
    j["input"] = out.points.size();
    j["invalid"] = out.points.size() - errors.size();
    j["failure"] = fail;
    j["max_angle_deg"] = angle;
    for (auto &x : radial)
        j["radial"].push_back(stats(x));
    for (auto &x : grid)
        j["grid"].push_back(stats(x));
    return out;
}
J stability(const Seed &s, const Request &r, Job &job) {
    auto vs = training(r);
    std::set<string> groups;
    for (auto &f : r.frames)
        if (f.active() && f.split == "fit")
            groups.insert(f.group);
    if (groups.size() < 7)
        return {{"reason", "need seven groups"}};
    J result = J::array();
    int count = 0;
    for (auto &g : groups) {
        if (count++ >= 3)
            break;
        Seed t = s;
        t.poses.clear();
        Views sample;
        int i = 0;
        for (auto &f : r.frames)
            if (f.active() && f.split == "fit") {
                if (f.group != g) {
                    sample.push_back(vs[i]);
                    t.poses.push_back(s.poses[i]);
                }
                i++;
            }
        J l;
        if (sample.size() < 6 || !refine(t, sample, 2, r, job, l)) {
            result.push_back({{"omit", g}, {"reason", "not converged"}});
            continue;
        }
        vector<double> angles;
        for (int y = 1; y < 12; y++)
            for (int x = 1; x < 20; x++) {
                P p(x * r.w / 20., y * r.h / 12.);
                V a, b;
                if (t.k.ray(p, a) && s.k.ray(p, b))
                    angles.push_back(atan2(norm(a.cross(b)), a.dot(b)) * 180 / CV_PI);
            }
        auto a = stats(angles);
        result.push_back({{"omit", g},
                          {"parameters", t.k.params()},
                          {"ray_deg_p95", a["p95"]},
                          {"ray_count", angles.size()}});
    }
    return result;
}
} // namespace mono
