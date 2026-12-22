#include "RigInitializer.hpp"
namespace studio::rig {
Dataset collect(const J &snapshot, bool review, const Options &options, Job &job) {
    job.check();
    Dataset data;
    auto &manifest = snapshot.at("manifest"), &target = snapshot.at("target");
    auto rule = snapshot.at("association").get<string>();
    if (review)
        require(rule == "dataset_pair" && target.at("kind") == "checkerboard",
                "expected explicit checkerboard review");
    else
        require((rule == "trigger" || rule == "stationary" || rule == "time") &&
                    target.contains("measured_feature_mm"),
                "synchronized observations and a measured target required");
    for (auto &sensor : manifest.at("sensors")) {
        auto id = sensor.get<string>();
        auto &p = snapshot.at("profiles").at(id);
        require(data.cameras.emplace(id, camera(p.at("model"), p.at("parameters"))).second,
                "duplicate sensor");
    }
    require(data.cameras.size() >= 2, "need at least two cameras");
    for (auto &[a, b] : options.ignore)
        require(a < b && data.cameras.count(a) && data.cameras.count(b), "invalid ignored edge");
    std::set<size_t> seen, removed;
    std::set<string> ids;
    for (auto &row : snapshot.at("groups")) {
        job.check();
        string split = row.at("split");
        if (!review && split != "fit" && split != "holdout")
            continue;
        Capture group;
        group.id = row.at("group_id");
        require(ids.insert(group.id).second, "duplicate group");
        string partition;
        std::set<string> present;
        for (auto &member : row.at("members")) {
            size_t index = member.at("index");
            string sensor = member.at("sensor_id");
            auto &sample = snapshot.at("observations").at(index);
            require(seen.insert(index).second && present.insert(sensor).second &&
                        sample.at("sensor_id") == sensor,
                    "frame reuse or sensor mismatch");
            if (review) {
                auto part = manifest.at("frames").at(index).value("review_partition", "");
                require(split == "inspection" && (part == "development" || part == "evaluation") &&
                            (partition.empty() || part == partition),
                        "explicit review partition required");
                partition = part;
            }
            bool held = review ? partition == "evaluation" : split == "holdout";
            string reason;
            if (!held && options.remove.count(index)) {
                removed.insert(index);
                data.removed += sample.at("points").size();
                reason = "disabled";
            } else {
                auto o = readObservation(sample, target, review, data.cameras.at(sensor));
                o.index = index;
                if (o.view.p.empty() || (!held && !o.pose))
                    reason = "unresolved_or_invalid";
                else
                    group.views.emplace(sensor, std::move(o));
            }
            if (!reason.empty())
                data.excluded.push_back(
                    {{"index", index}, {"sensor_id", sensor}, {"group_id", group.id}, {"reason", reason}});
        }
        if (review ? partition == "evaluation" : split == "holdout")
            data.held.push_back(std::move(group));
        else if (group.views.size() >= 2 && (review || row.at("eligible_for_fit") == true))
            data.fit.push_back(std::move(group));
        else
            data.excluded.push_back({{"group_id", group.id}, {"reason", "insufficient_views"}});
    }
    require(removed == options.remove, "unknown or protected observation");
    return data;
}
namespace {
struct Sample {
    string id;
    Pose relative;
    double weight;
};
J aggregate(const Pair &key, const vector<Sample> &samples, bool ignored) {
    auto initial = center(samples);
    vector<double> rotation, translation;
    for (auto &s : samples) {
        rotation.push_back(norm(logRotation(s.relative.rot() * initial.rot().t())));
        translation.push_back(norm(s.relative.t() - initial.t()));
    }
    double r = std::clamp(5 * quantile(rotation, .5), .02, .25),
           t = std::max(.005, 5 * quantile(translation, .5));
    vector<Sample> inliers;
    J out = {{"from", key.first}, {"to", key.second},     {"ignored", ignored},     {"tree", false},
             {"bridge", false},   {"groups", J::array()}, {"outliers", J::array()}, {"evidence", J::array()},
             {"matrix", nullptr}, {"weight", 0.}};
    double w = 0;
    for (size_t i = 0; i < samples.size(); i++) {
        auto &s = samples[i];
        bool keep = rotation[i] <= r && translation[i] <= t;
        out["evidence"].push_back({{"group_id", s.id},
                                   {"weight", s.weight},
                                   {"angle_rad", rotation[i]},
                                   {"distance_m", translation[i]},
                                   {"accepted", keep}});
        out[keep ? "groups" : "outliers"].push_back(s.id);
        if (keep) {
            inliers.push_back(s);
            w += s.weight;
        }
    }
    bool valid = inliers.size() >= 3 && inliers.size() * 2 > samples.size();
    out["valid"] = valid;
    if (valid) {
        Pose p = center(inliers);
        double ratio = double(inliers.size()) / samples.size();
        double angle = quantile(rotation, .5), dist = quantile(translation, .5);
        out["matrix"] = matrix(p);
        out["weight"] = w * ratio / (1 + angle / .02 + dist / .005);
        out["median_angle_rad"] = angle;
        out["median_distance_m"] = dist;
    } else
        out["reason"] = "insufficient_consensus";
    return out;
}
} // namespace
J edges(const Dataset &data, const Options &options, Job &job) {
    std::map<Pair, vector<Sample>> samples;
    for (auto &group : data.fit) {
        job.check();
        for (auto i = group.views.begin(); i != group.views.end(); ++i)
            for (auto j = std::next(i); j != group.views.end(); ++j) {
                auto &a = i->second, &b = j->second;
                auto rel = compose(*b.pose, inverse(*a.pose));
                double weight = std::sqrt(double(a.view.p.size()) * b.view.p.size()) /
                                (1 + a.rms * a.rms + b.rms * b.rms);
                samples[{i->first, j->first}].push_back({group.id, rel, weight});
            }
    }
    J result = J::array();
    for (auto &[key, points] : samples) {
        job.check();
        result.push_back(aggregate(key, points, options.ignore.count(key)));
    }
    return result;
}
} // namespace studio::rig
