#include "Bundle.hpp"
namespace mono {
// Fit the central scales to actual, invertible OpenCV rays with fixed shape.
static Camera transfer(Camera k, const Camera &base, const Views &vs) {
    double xx = 0, yy = 0, xu = 0, yv = 0;
    k.a[0] = k.a[1] = 1;
    k.a[2] = k.a[3] = 0;
    for (auto &v : vs)
        for (size_t i = 0; i < v.p.size(); i += 5) {
            P p = v.p[i], q;
            V d;
            if (base.ray(p, d) && k.project(d, q)) {
                xx += q.x * q.x;
                yy += q.y * q.y;
                xu += q.x * (p.x - base.a[2]);
                yv += q.y * (p.y - base.a[3]);
            }
        }
    k.a[0] = xu / xx;
    k.a[1] = yv / yy;
    k.a[2] = base.a[2];
    k.a[3] = base.a[3];
    return k;
}
vector<Seed> initialize(const Views &vs, int m, const Request &r, Job &job, J &log, bool fish) {
    vector<std::pair<Camera, string>> trials;
    if (r.options.contains("initial"))
        trials.push_back({camera(models[m], r.options.at("initial")), "assisted"});
    else {
        Camera base;
        bool ready = false;
        if (m < 2 || fish)
            try {
                auto s = opencvSeed(vs, m < 2 ? m : 1, r, job, log);
                if (m < 2)
                    return {s};
                base = s.k;
                ready = true;
            } catch (const std::exception &e) {
                log.push_back({{"error", e.what()}});
            }
        vector<P> shapes = m == 2   ? vector<P>{{-.2, .55}, {0, .5}, {.25, .6}, {.55, .45}}
                           : m == 3 ? vector<P>{{.4, .8}, {.55, 1}, {.65, 1.3}, {.75, .7}}
                                    : vector<P>{{0, 0}};
        for (auto shape : shapes) {
            for (double scale : {.24, .34, .48, .70, 1.}) {
                double f = std::max(r.w, r.h) * scale * (m == 2 ? 1 + shape.x : 1);
                Camera k{m, {f, f, (r.w - 1) * .5, (r.h - 1) * .5, shape.x, shape.y}};
                trials.push_back({k, "local IPPE grid"});
                if (ready && scale == .48)
                    trials.push_back({transfer(k, base, vs), "fisheye ray scale fit"});
            }
        }
    }
    vector<std::pair<double, Seed>> ranked;
    for (auto &[k, source] : trials) {
        job.check();
        Seed s{k, {}, source == "assisted", source};
        J entry = {{"initial", k.params()}, {"source", source}};
        for (auto &v : vs) {
            Pose p;
            if (!boardPose(v, k, p)) {
                entry["failed_frame"] = v.id;
                break;
            }
            s.poses.push_back(p);
        }
        entry["frames"] = s.poses.size();
        if (s.poses.size() == vs.size()) {
            double loss = r.options.value("loss_scale_px", 1.5);
            entry["robust_rms"] = score(s, vs, loss);
            // All candidates see the same subset. Full pose refinement starts afresh.
            Views subset;
            Seed t = s;
            t.poses.clear();
            size_t count = std::min<size_t>(6, vs.size());
            for (size_t i = 0; i < count; i++) {
                size_t k = i * (vs.size() - 1) / (count - 1);
                subset.push_back(vs[k]);
                t.poses.push_back(s.poses[k]);
            }
            J trace;
            try {
                if (refine(t, subset, 0, r, job, trace)) {
                    double cost = score(t, subset, loss);
                    entry["short_cost"] = cost;
                    entry["short_frames"] = count;
                    entry["short_iterations"] = trace.back()["iterations_cost_seconds"].size();
                    if (std::isfinite(cost))
                        ranked.emplace_back(cost, s);
                } else
                    entry["error"] = "candidate pose refinement failed";
            } catch (const std::exception &e) {
                entry["error"] = e.what();
            }
        } else
            entry["error"] = "inverse domain or IPPE failed";
        log.push_back(entry);
    }
    std::stable_sort(ranked.begin(), ranked.end(), [](auto &a, auto &b) { return a.first < b.first; });
    vector<Seed> out;
    for (auto &e : ranked) {
        out.push_back(e.second);
        if (out.size() == 3)
            break;
    }
    if (out.empty())
        throw std::runtime_error(
            "INIT_FAILED: check resolution, board geometry, angular coverage and pose diversity");
    return out;
}
} // namespace mono
