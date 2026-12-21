#include "RigPreparation.hpp"
#include <algorithm>
#include "core/CalibrationService.hpp"
#include "io/PublishDirectory.hpp"
#include "rig/GroupBuilder.hpp"
#include "rig/TargetPose.hpp"
#include "target/TargetRegistry.hpp"
namespace studio {
using namespace mono;
namespace {
struct Profile {
    Camera k;
    int w, h;
    string fingerprint, id;
};
string checkedFile(const fs::path &file) {
    if (!fs::is_regular_file(file))
        throw std::invalid_argument("missing file: " + file.generic_u8string());
    auto raw = bytes(file);
    if (raw.empty() || raw.size() != fs::file_size(file))
        throw std::runtime_error("cannot read " + file.generic_u8string());
    return raw;
}
Profile profile(const J &ref, const fs::path &base) {
    auto raw = checkedFile(base / fs::u8path(ref.at("path").get<string>()));
    auto doc = J::parse(raw);
    auto id = ref.at("profile_id").get<string>();
    if (id.empty() || doc.at("run_id") != id || digest(raw) != ref.at("sha256") ||
        doc.at("solver_usable") != true || doc.at("converged") != true || doc.at("source") != "real_images")
        throw std::invalid_argument("invalid, changed or mismatched camera profile: " + id);
    int w = doc.at("image_size").at(0), h = doc.at("image_size").at(1);
    if (w <= 0 || h <= 0)
        throw std::invalid_argument("invalid profile dimensions");
    return {loadCamera(doc), w, h, digest(raw), id};
}
J analyze(const string &raw, const Profile &profile, const Target &target, Job &job) {
    auto image = cv::imdecode(cv::Mat(1, int(raw.size()), CV_8U, const_cast<char *>(raw.data())),
                              cv::IMREAD_GRAYSCALE | cv::IMREAD_IGNORE_ORIENTATION);
    J out = {
        {"candidates", J::array()}, {"selected", nullptr}, {"usable_for_rig", false}, {"points", J::array()}};
    if (image.empty() || image.cols != profile.w || image.rows != profile.h) {
        out["reason"] = image.empty() ? "decode_failed" : "profile_resolution_mismatch";
        return out;
    }
    auto obs = detectTarget(target, image).data;
    out["points"] = std::move(obs.at("points"));
    obs.erase("points");
    out["target_check"] = obs;
    out["reason"] = obs.at("reason");
    out["pose_frame"] = obs.at("orientation_resolved") == true ? "T_camera_board" : "T_camera_local_grid";
    View v;
    v.id = target.id;
    for (auto &p : out.at("points")) {
        auto &xyz = p.at("xyz_m"), &uv = p.at("uv");
        v.x.push_back({xyz[0], xyz[1], xyz[2]});
        v.p.push_back({uv[0], uv[1]});
        v.ids.push_back(p.at("id"));
    }
    auto fits = estimateBoardPose(profile.k, profile.w, profile.h, v, job);
    for (auto &fit : fits)
        out["candidates"].push_back(fit.document());
    if (fits.empty()) {
        if (!v.p.empty())
            out["reason"] = "pose_failed";
    } else if (fits.size() > 1 && fits[1].rms - fits[0].rms <= .02) {
        out["reason"] = "ambiguous_planar_pose";
    } else {
        out["selected"] = 0;
        out["selection"] = "pixel_rms";
        out["usable_for_rig"] = obs.at("usable_for_rig");
    }
    return out;
}
R rotation(const J &obs, int index) {
    R r;
    const auto &m = obs.at("candidates").at(index).at("matrix");
    for (int i = 0; i < 3; i++)
        for (int j = 0; j < 3; j++)
            r(i, j) = m.at(i).at(j);
    return r;
}
double angle(const R &a, const R &b) {
    auto d = a * b.t();
    return std::acos(std::clamp((d(0, 0) + d(1, 1) + d(2, 2) - 1) * .5, -1., 1.));
}
// Only resolved, measured *fit* frames can vote on a near tie. Never use validation peers.
void resolveTies(J &groups, J &frames) {
    using Pair = std::pair<string, string>;
    std::map<Pair, vector<R>> references;
    for (auto &g : groups) {
        if (g.at("split") != "fit")
            continue;
        for (auto &a : g.at("members"))
            for (auto &b : g.at("members")) {
                if (a.at("index") == b.at("index"))
                    continue;
                auto &x = frames.at(a.at("index").get<size_t>()), &y = frames.at(b.at("index").get<size_t>());
                if (x.at("usable_for_rig") == true && y.at("usable_for_rig") == true)
                    references[{a.at("sensor_id"), b.at("sensor_id")}].push_back(rotation(x, 0) *
                                                                                 rotation(y, 0).t());
            }
    }
    for (auto &g : groups) {
        if (g.at("split") != "fit")
            continue;
        for (auto &a : g.at("members")) {
            auto &x = frames.at(a.at("index").get<size_t>());
            if (x.at("reason") != "ambiguous_planar_pose" ||
                x.at("target_check").at("usable_for_rig") != true)
                continue;
            vector<double> errors[2];
            for (auto &b : g.at("members")) {
                auto &y = frames.at(b.at("index").get<size_t>());
                if (y.at("usable_for_rig") != true || y.at("selection") != "pixel_rms")
                    continue;
                auto &refs = references[{a.at("sensor_id"), b.at("sensor_id")}];
                if (refs.size() < 3)
                    continue;
                for (int k = 0; k < 2; k++) {
                    auto relative = rotation(x, k) * rotation(y, 0).t();
                    for (auto &r : refs)
                        errors[k].push_back(angle(relative, r));
                }
            }
            if (errors[0].empty())
                continue;
            size_t mid = errors[0].size() / 2;
            for (auto &v : errors)
                std::sort(v.begin(), v.end());
            double e0 = errors[0][mid], e1 = errors[1][mid];
            x["median_rotation_error_rad"] = {e0, e1};
            if (std::min(e0, e1) < CV_PI / 180 && std::abs(e0 - e1) > CV_PI / 180) {
                x["selected"] = e0 < e1 ? 0 : 1;
                x["selection"] = "fit_rotation_consistency";
                x["usable_for_rig"] = true;
                x["reason"] = "";
            }
        }
    }
}
} // namespace
J readRig(const fs::path &folder) {
    auto data = J::parse(checkedFile(folder / "rig.json"));
    auto checksum = data.at("checksum");
    data.erase("checksum");
    if (data.at("schema_version") != 2 || data.at("task") != "rig_prepare" || checksum != digest(data.dump()))
        throw std::invalid_argument("invalid rig preparation or checksum");
    return data;
}

J prepareRig(const fs::path &manifest, const fs::path &output, const fs::path &reuse, Job &job) {
    auto out = fs::absolute(output).lexically_normal();
    if (fs::exists(out) || out.filename().empty())
        throw std::invalid_argument("choose a new rig directory");
    auto base = fs::absolute(manifest).parent_path();
    auto cfg = J::parse(checkedFile(manifest));
    auto result = buildGroups(cfg, job);
    auto target = Target::parse(cfg.at("target"));
    auto boardHash = digest(target.config().dump());
    std::map<string, Profile> profiles;
    for (auto &sensor : cfg.at("sensors")) {
        auto id = sensor.get<string>();
        auto p = profile(cfg.at("profiles").at(id), base);
        result["profiles"][id] = {{"profile_id", p.id},
                                  {"sha256", p.fingerprint},
                                  {"model", models.at(p.k.m)},
                                  {"parameters", p.k.params()},
                                  {"image_size", {p.w, p.h}}};
        profiles.emplace(id, p);
    }
    std::map<string, J> previous;
    if (!reuse.empty()) {
        auto old = readRig(reuse);
        for (auto &sample : old.at("observations"))
            previous.emplace(sample.at("cache_key").get<string>(), sample);
    }
    auto &rows = cfg.at("frames");
    auto &frames = result["observations"] = J::array();
    size_t hits = 0, valid = 0, matched = 0;
    std::map<string, string> seen;
    for (size_t i = 0; i < rows.size(); ++i) {
        job.check("检测与姿态 " + std::to_string(i + 1) + "/" + std::to_string(rows.size()));
        auto &f = rows[i];
        auto sensor = f.at("sensor_id").get<string>();
        auto &p = profiles.at(sensor);
        auto file = (base / fs::u8path(f.at("path").get<string>())).lexically_normal();
        auto raw = checkedFile(file);
        string hash = digest(raw);
        if (f.contains("sha256") && f.at("sha256") != hash)
            throw std::invalid_argument("changed photo: " + file.generic_u8string());
        auto [found, inserted] = seen.emplace(hash, file.generic_u8string());
        if (!inserted)
            throw std::invalid_argument("reused image: " + found->second + " / " + file.generic_u8string());
        string key = digest(
            J::array({"rig-pose-v1", cv::getVersionString(), sensor, hash, p.fingerprint, boardHash}).dump());
        J entry;
        if (previous.count(key)) {
            entry = std::move(previous.at(key));
            ++hits;
            // A previous group's vote cannot be reused with new groups or a different split.
            entry.erase("median_rotation_error_rad");
            if (entry.value("selection", "") == "fit_rotation_consistency") {
                entry.erase("selection");
                entry["reason"] = "ambiguous_planar_pose";
                entry["selected"] = nullptr;
                entry["usable_for_rig"] = false;
            }
        } else
            entry = analyze(raw, p, target, job);
        auto rel = file.lexically_relative(out);
        entry["path"] = (rel.empty() ? file : rel).generic_u8string();
        entry["sensor_id"] = sensor;
        entry["frame_id"] = f.at("frame_id");
        entry["image_sha256"] = hash;
        entry["profile_id"] = p.id;
        entry["cache_key"] = key;
        entry["cache_hit"] = previous.count(key) > 0;
        frames.push_back(std::move(entry));
    }
    resolveTies(result["groups"], frames);
    for (auto &entry : frames)
        valid += !entry.at("selected").is_null();
    for (auto &g : result.at("groups")) {
        int ready = 0;
        for (auto &member : g.at("members"))
            ready += frames.at(member.at("index").get<size_t>()).at("usable_for_rig") == true;
        g["eligible_views"] = ready;
        g["eligible_for_fit"] =
            ready >= 2 && g.at("split") == "fit" && result.at("association") != "dataset_pair";
        matched += g.at("eligible_for_fit") == true;
    }
    result["schema_version"] = 2;
    result["task"] = "rig_prepare";
    result["manifest"] = cfg;
    result["target"] = target.config();
    result["summary"] = {{"groups", result.at("groups").size()},
                         {"unmatched", result.at("unmatched").size()},
                         {"ties", result.at("ambiguous").size()},
                         {"frames", frames.size()},
                         {"poses", valid},
                         {"eligible_fit_groups", matched},
                         {"cache_hits", hits},
                         {"phase", "prepared"}};
    result["checksum"] = digest(result.dump());
    auto tmp = out;
    tmp += ".tmp-" + std::to_string(cv::getTickCount());
    job.check();
    if (!fs::create_directories(tmp))
        throw std::runtime_error("cannot stage rig run");
    try {
        writeFile(tmp / "rig.json", result.dump());
        readRig(tmp);
        publishDirectory(tmp, out, job);
    } catch (...) {
        std::error_code ec;
        fs::remove_all(tmp, ec);
        throw;
    }
    return result.at("summary");
}
} // namespace studio
