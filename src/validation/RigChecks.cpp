#include "RigChecks.hpp"
#include "rig/RigInitializer.hpp"
#include "rig/TargetPose.hpp"
#include "target/Detect.hpp"
#include "io/PublishDirectory.hpp"
#include "core/CalibrationService.hpp"
namespace studio {
using namespace mono;
using namespace rig;
namespace {
J stats(const vector<double> &errors) {
    return {{"points", errors.size()},
            {"median_px", errors.empty() ? J(nullptr) : J(quantile(errors, .5))},
            {"p95_px", errors.empty() ? J(nullptr) : J(quantile(errors, .95))}};
}
J cycleChecks(const J &graph, Job &job) {
    // Use direct measurements only, never a product of the final optimized poses.
    J cycles = J::array();
    std::map<Pair, const J *> tree;
    for (auto &e : graph.at("edges"))
        if (e.at("tree") == true)
            tree[{e.at("from"), e.at("to")}] = &e;
    for (auto &edge : graph.at("edges")) {
        job.check();
        if (!edge.contains("tree_difference_m"))
            continue;
        auto a = edge.at("from").get<string>(), b = edge.at("to").get<string>();
        auto x = graph.at("nodes").at(a).at("path").get<vector<string>>();
        auto y = graph.at("nodes").at(b).at("path").get<vector<string>>();
        size_t n = 0;
        while (n < x.size() && n < y.size() && x[n] == y[n])
            ++n;
        require(n > 0, "invalid fundamental cycle");
        vector<string> path;
        for (size_t i = x.size(); i-- > n - 1;)
            path.push_back(x[i]);
        path.insert(path.end(), y.begin() + n, y.end());
        std::set<string> groups;
        bool independent = true;
        auto add = [&](const J &e) {
            for (auto &id : e.at("groups"))
                if (!groups.insert(id.get<string>()).second)
                    independent = false;
        };
        add(edge);
        for (size_t i = 1; i < path.size(); i++)
            add(*tree.at(std::minmax(path[i - 1], path[i])));
        path.push_back(a);
        cycles.push_back({{"path", path},
                          {"disjoint_groups", independent},
                          {"angle_rad", edge.at("tree_difference_rad")},
                          {"translation_m", edge.at("tree_difference_m")}});
    }
    return cycles;
}
} // namespace
RigCheck checkRig(const J &snapshot, const J &bundle, const string &first, const string &second,
                  double measured, Job &job) {
    job.check();
    require(first != second && bundle.at("task") == "rig_bundle" &&
                bundle.at("rig_digest") == digest(snapshot.dump()),
            "distinct cameras and matching input snapshot required");
    bool review = bundle.at("mode") == "dataset_review";
    require(std::isfinite(measured) && measured >= 0 && (!review || measured == 0),
            "invalid measured baseline");
    auto data = collect(snapshot, review, {}, job);
    string ids[] = {first, second};
    Camera cameras[2];
    cv::Size size[2];
    Pose poses[2];
    for (int i = 0; i < 2; i++) {
        auto &p = bundle.at("profiles").at(ids[i]);
        cameras[i] = camera(p.at("model"), p.at("parameters"));
        size[i] = cv::Size(p.at("image_size").at(0).get<int>(), p.at("image_size").at(1).get<int>());
        poses[i] = decode(bundle.at("poses").at(ids[i]));
    }
    Pose relative = compose(inverse(poses[1]), poses[0]);
    double baseline = 1000 * norm(relative.t());
    RigCheck result;
    auto &rect = result.rect;
    rect = rectifyStereo(cameras[0], cameras[1], size[0], size[1], relative, job);
    auto &report = result.report;
    report = {{"task", "rig_check"},
              {"schema_version", 2},
              {"mode", bundle.at("mode")},
              {"rig_digest", bundle.at("rig_digest")},
              {"bundle_digest", digest(bundle.dump())},
              {"cameras", {first, second}},
              {"right_from_left_m", matrix(relative)},
              {"baseline_mm", baseline},
              {"measured_baseline_mm", measured ? J(measured) : J(nullptr)},
              {"baseline_delta_mm", measured ? J(baseline - measured) : J(nullptr)},
              {"rectification", rect.spec},
              {"cycles", cycleChecks(bundle.at("initialization"), job)},
              {"groups", J::array()},
              {"missing", J::array()}};
    vector<double> vertical, errors[2];
    int used[2] = {};
    for (auto &group : data.held) {
        job.check();
        if (!group.views.count(first) || !group.views.count(second)) {
            report["missing"].push_back(group.id);
            continue;
        }
        auto &a = group.views.at(first), &b = group.views.at(second);
        J item = {{"group_id", group.id}, {"index", {a.index, b.index}}, {"frames", {a.view.id, b.view.id}}};
        vector<double> dy;
        if (rect.ready()) {
            std::map<int, P> pixels;
            for (size_t j = 0; j < a.view.ids.size(); j++)
                if (auto p = rect.pixel(0, a.view.p[j]))
                    pixels[a.view.ids[j]] = *p;
            for (size_t j = 0; j < b.view.ids.size(); j++) {
                auto p = rect.pixel(1, b.view.p[j]);
                auto match = pixels.find(b.view.ids[j]);
                if (p && match != pixels.end())
                    dy.push_back(std::abs(p->y - match->second.y));
            }
            vertical.insert(vertical.end(), dy.begin(), dy.end());
        }
        item["vertical"] = stats(dy);
        for (int i = 0; i < 2; i++) {
            auto &source = i ? b : a, &target = i ? a : b;
            // Keep detector order until the planar candidate is selected, just as in M01.
            // Reordering the solver input can change convergence of near-coincident IPPE seeds.
            auto raw = source.view;
            if (source.flipped)
                std::reverse(raw.p.begin(), raw.p.end());
            auto candidates = estimateBoardPose(cameras[i], size[i].width, size[i].height, raw, job);
            if (candidates.empty() ||
                (candidates.size() > 1 && candidates[1].rms - candidates[0].rms <= .02)) {
                item["prediction"].push_back(
                    {{"reason", candidates.empty() ? "pose_failed" : "ambiguous_source_pose"}});
                continue;
            }
            if (source.flipped)
                candidates[0].pose = compose(candidates[0].pose, gridReversal(raw));
            auto pose = compose(i ? inverse(relative) : relative, candidates[0].pose);
            auto r = pose.rot();
            vector<double> local;
            for (size_t j = 0; j < target.view.x.size(); ++j) {
                P pixel;
                auto x = r * target.view.x[j] + pose.t();
                if (cameras[1 - i].project(x, pixel))
                    local.push_back(norm(pixel - target.view.p[j]));
            }
            auto summary = stats(local);
            summary["invalid"] = target.view.p.size() - local.size();
            summary["source_pose"] = matrix(candidates[0].pose);
            item["prediction"].push_back(summary);
            if (!local.empty())
                ++used[i];
            errors[i].insert(errors[i].end(), local.begin(), local.end());
        }
        report["groups"].push_back(std::move(item));
    }
    report["vertical"] = stats(vertical);
    for (int i = 0; i < 2; i++) {
        auto d = stats(errors[i]);
        d["groups"] = used[i];
        d["from"] = ids[i];
        d["to"] = ids[1 - i];
        report["directions"].push_back(d);
    }
    return result;
}
cv::Mat RigCheck::render(const J &snapshot, const fs::path &root, size_t group, int side) const {
    auto i = report.at("groups").at(group).at("index").at(side).get<size_t>();
    auto &sample = snapshot.at("observations").at(i);
    auto raw = bytes(root / fs::u8path(sample.at("path").get<string>()));
    require(!raw.empty() && digest(raw) == sample.at("image_sha256"), "missing or changed raw image");
    auto img = cv::imdecode(cv::Mat(1, int(raw.size()), CV_8U, raw.data()),
                            cv::IMREAD_COLOR | cv::IMREAD_IGNORE_ORIENTATION);
    return rect.remap(side, img);
}
void saveChecks(const RigCheck &result, const J &snapshot, const fs::path &root, const fs::path &output,
                Job &job) {
    job.check();
    auto dest = fs::absolute(output).lexically_normal();
    require(!dest.filename().empty() && !fs::exists(dest), "choose new validation directory");
    auto tmp = dest;
    tmp += ".tmp-" + std::to_string(cv::getTickCount());
    if (!fs::create_directories(tmp))
        throw std::runtime_error("cannot stage validation");
    try {
        auto report = result.report;
        if (result.rect.ready()) {
            saveImage(tmp / "common.png", result.rect.common);
            for (int side = 0; side < 2; side++)
                saveImage(tmp / (side ? "mask2.png" : "mask1.png"), result.rect.mask[side]);
            size_t index = 0;
            for (auto &group : report.at("groups")) {
                job.check();
                for (int side = 0; side < 2; side++) {
                    auto name = std::to_string(index) + (side ? "-right.png" : "-left.png");
                    saveImage(tmp / name, result.render(snapshot, root, index, side));
                    group["images"].push_back(name);
                }
                ++index;
            }
        }
        writeFile(tmp / "checks.json", report.dump(2));
        require(J::parse(bytes(tmp / "checks.json")) == report, "validation readback mismatch");
        publishDirectory(tmp, dest, job);
    } catch (...) {
        std::error_code ec;
        fs::remove_all(tmp, ec);
        throw;
    }
}
} // namespace studio
