#include "CalibrationService.hpp"
#include <ceres/version.h>
namespace mono {
static J outliers(const Eval &e) {
    vector<double> deviation;
    for (auto &p : e.points)
        if (p.valid)
            deviation.push_back(norm(p.pred - p.obs));
    double middle = stats(deviation).at("median");
    for (auto &d : deviation)
        d = std::abs(d - middle);
    double mad = stats(deviation).at("median");
    double cutoff = middle + std::max(.05, 4.5 * 1.4826 * mad);
    J marks = J::array();
    for (auto &p : e.points)
        if (p.valid && norm(p.pred - p.obs) > cutoff)
            marks.push_back(
                {{"frame_id", p.id}, {"corner_id", p.corner}, {"error_px", norm(p.pred - p.obs)}});
    return {{"median_px", middle}, {"mad_px", mad}, {"threshold_px", cutoff}, {"points", marks}};
}
J boardJson(BoardSpec b) {
    return {{"type", "checkerboard"},
            {"inner_cols", b.cols},
            {"inner_rows", b.rows},
            {"square_mm", b.step * 1000}};
}
Camera loadCamera(const J &d) {
    if (d.at("schema_version") != 1)
        throw std::invalid_argument("schema");
    return camera(d.at("model"), d.at("parameters"));
}
void validateFinal(RunSet &set, const Request &r, string id, Job &job) {
    if (set.fingerprint != key(r) || !set.finalModel.empty())
        throw std::invalid_argument("stale or already reviewed");
    auto &run = set.runs.at(id);
    if (!run.ok())
        throw std::invalid_argument("invalid candidate");
    checkFiles(r, job);
    if (std::none_of(r.frames.begin(), r.frames.end(),
                     [](auto &f) { return f.active() && f.split == "holdout"; })) {
        run.doc["holdout"]["reason"] = "no active holdout images";
        return;
    }
    job.check("最终复核 " + id);
    auto e = evaluate(run.seed, r, "holdout", job);
    set.finalModel = id;
    run.doc["holdout"] = e.summary;
    run.eval["holdout"] = std::move(e);
    if (run.doc["holdout"]["points"] > 0)
        run.doc["status"] = "review";
}
static J validateSplit(const Request &r, const vector<string> &ids, int &orientation) {
    if (ids.empty() || std::set<string>(ids.begin(), ids.end()).size() != ids.size())
        throw std::invalid_argument("empty or repeated camera model");
    J split = {{"fit", J::array()}, {"select", J::array()}, {"holdout", J::array()}};
    if (r.w <= 0 || r.h <= 0 || !(r.board.step > 0 && std::isfinite(r.board.step)))
        throw std::invalid_argument("invalid geometry");
    for (auto &id : ids)
        if (std::find(models.begin(), models.end(), id) == models.end())
            throw std::invalid_argument("unknown model");
    std::map<string, string> groups;
    std::set<string> frames, hashes;
    orientation = 0;
    for (auto &f : r.frames)
        if (f.active()) {
            if (f.id.empty() || !frames.insert(f.id).second ||
                (!f.hash.empty() && !hashes.insert(f.hash).second))
                throw std::invalid_argument("duplicate frame or content: " + f.id);
            if ((orientation && orientation != f.orientation) || (f.w && f.w != r.w) || (f.h && f.h != r.h))
                throw std::invalid_argument("geometry mismatch: " + f.id);
            orientation = f.orientation;
            if (groups.count(f.group) && groups[f.group] != f.split)
                throw std::invalid_argument("split leak");
            groups[f.group] = f.split;
            split.at(f.split).push_back(f.id);
        }
    checkGrouping(r);
    training(r);
    return split;
}
J checkedSplit(const Request &r, const vector<string> &ids) {
    int orientation;
    return validateSplit(r, ids, orientation);
}
RunSet calibrate(const Request &r, vector<string> ids, string final, Job &job, string source) {
    RunSet set;
    set.fingerprint = key(r);
    auto now = std::chrono::system_clock::now().time_since_epoch().count();
    set.id = std::to_string(now) + "-" + set.fingerprint.substr(0, 10);
    int orientation;
    auto split = validateSplit(r, ids, orientation);
    for (auto &id : ids) {
        auto &run = set.runs[id];
        auto &doc = run.doc;
        int m = int(std::find(models.begin(), models.end(), id) - models.begin());
        double t = double(cv::getTickCount());
        try {
            run.seed = solve(r, m, job, run.log);
            auto &k = run.seed.k;
            job.check("评估 " + id);
            J angles = J::array(), areas = J::array(), touch = J::array();
            for (auto &p : run.seed.poses)
                angles.push_back(acos(std::min(1., abs(p.rot()(2, 2)))) * 180 / CV_PI);
            for (auto &f : r.frames)
                if (f.active() && f.split == "fit")
                    areas.push_back(f.area);
            auto params = k.params();
            for (auto &[name, b] : run.log["stages"].back()["bounds"].items())
                for (auto x : b)
                    if (abs(params[name].get<double>() - x.get<double>()) < 1e-5)
                        touch.push_back(name);
            J quality = {
                {"policy_id", nullptr},
                {"all_required_passed", false},
                {"reason", "No certified device policy. Verify capture independence and metric scale."},
                {"tilts_deg", angles},
                {"area_fraction", areas},
                {"bounds_hit", touch},
                {"rank", run.log.at("rank")},
                {"coverage", coverage(r)},
                {"leave_group_out", stability(run.seed, r, job)},
                {"uncertainty", run.log.at("uncertainty")},
                {"domain", m == 1 ? "positive Z, monotonic interval" : "inverse-consistent rays"}};
            if (m == 1)
                quality["monotone_limit_deg"] = k.limit() * 180 / CV_PI;
            doc = {{"schema_version", 1},
                   {"software", "CalibStudio 1.0"},
                   {"opencv", CV_VERSION},
                   {"ceres", CERES_VERSION_STRING},
                   {"run_id", set.id + "-" + id},
                   {"input_fingerprint", digest(set.fingerprint + id)},
                   {"observation_key", set.fingerprint},
                   {"source", source},
                   {"init_mode", r.options.value("locks", vector<string>{}).empty()
                                     ? (run.seed.manual ? "assisted" : "auto")
                                     : "locked"},
                   {"model", id},
                   {"image_size", {r.w, r.h}},
                   {"board", boardJson(r.board)},
                   {"parameters", params},
                   {"solver_usable", true},
                   {"converged", true},
                   {"status", "fit_only"},
                   {"split", split},
                   {"quality", quality},
                   {"origin", "top-left pixel center, raw EXIF ignored"},
                   {"pose", "T_C_B m"},
                   {"exif_orientation", orientation},
                   {"detector_version", "raw-sb-v1"},
                   {"options", r.options},
                   {"holdout", stats({})}};
            doc["holdout"]["reason"] = "not opened";
            for (string part : {"fit", "select"}) {
                auto &e = run.eval[part];
                e = evaluate(run.seed, r, part, job);
                doc[part] = e.summary;
            }
            if (doc["fit"]["invalid"] != 0)
                throw std::runtime_error("invalid final fit projection or mask");
            doc["quality"]["outliers"] = outliers(run.eval.at("fit"));
            doc["elapsed_s"] = (cv::getTickCount() - t) / cv::getTickFrequency();
        } catch (const std::exception &e) {
            doc = {{"model", id}, {"status", "failed"}, {"reason", e.what()}};
        }
    }
    // Only common valid selection observations are eligible for comparison.
    std::map<std::pair<string, int>, int> hits;
    int count = 0;
    for (auto &[id, a] : set.runs)
        if (a.ok()) {
            count++;
            for (auto &e : a.eval["select"].points)
                if (e.valid)
                    hits[{e.id, e.corner}]++;
        }
    double best = INFINITY;
    for (auto &[id, a] : set.runs)
        if (a.ok()) {
            vector<double> x, edge;
            for (auto &e : a.eval["select"].points)
                if (e.valid && hits[{e.id, e.corner}] == count) {
                    x.push_back(norm(e.obs - e.pred));
                    if (e.radius >= .8)
                        edge.push_back(x.back());
                }
            J c = stats(x);
            c["edge"] = stats(edge);
            c["fair"] = x.size() >= 54 && edge.size() >= 6 && a.doc["select"]["invalid"] == 0;
            if (c["fair"] == true && c["rms_px"].get<double>() < best) {
                best = c["rms_px"];
                set.recommended = id;
            }
            a.doc["common"] = c;
        }
    if (final == "auto")
        final = set.recommended;
    if (!final.empty() && set.runs.count(final) && set.runs.at(final).ok())
        validateFinal(set, r, final, job);
    job.check();
    return set;
}
} // namespace mono
