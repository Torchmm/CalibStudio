#include "validation/JointChecks.hpp"
#include "core/CalibrationService.hpp"
#include "io/PublishDirectory.hpp"
namespace studio::lvi {
using rig::require;
namespace {
J select(const J &d, const string &id, const J &channel, int segment) {
    auto &visual = d.at("initializer").at("visual");
    bool primary = id == d.at("reference");
    auto ids = (primary ? d.at("visual_holdout").at("ids") : channel.at("score_ids")).get<std::set<int>>();
    if (ids.empty())
        return nullptr;
    auto frames = &visual.at("timing").at("frames");
    if (!primary) {
        frames = nullptr;
        for (auto &m : visual.at("rig").at("members"))
            if (m.at("id") == id)
                frames = &m.at("frames");
        require(frames, "no member timing");
    }
    J choice = nullptr;
    double best = .25;
    for (auto &f : *frames)
        if (ids.count(f.at("sequence").get<int>())) {
            auto t = addNs(f.at("time_ns"), std::llround(channel.at("delta_ms").get<double>() * 1.e6));
            for (auto &scan : d.at("review").at("frames"))
                if (scan.at("held") == true) {
                    auto u = addNs(scan.at("stamp_ns"), std::llround(d.at("laser_ms").get<double>() * 1.e6));
                    double gap = std::abs(secondsSince(t, u));
                    if (gap < best) {
                        best = gap;
                        choice = {{"segment", segment},
                                  {"source", "source.json"},
                                  {"camera_id", id},
                                  {"sequence", f.at("sequence")},
                                  {"scan", scan.at("id")}};
                    }
                }
        }
    return choice;
}
ProjectionReview replay(const J &run, J request, const fs::path &source, Job &job) {
    request["source"] = source.filename().u8string();
    auto view = project(run, request, source.parent_path(), job);
    require(view.data.at("held_camera") == true && view.data.at("held_scan") == true &&
                !view.data.at("manual").get<bool>(),
            "expected both sensors withheld");
    view.data.at("request")["source"] = "source.json";
    return view;
}
} // namespace
J readCheck(const fs::path &dir, const fs::path &source, Job &job) {
    auto raw = bytes(dir / "report.json");
    require(digest(raw) == bytes(dir / "report.sha256"), "damaged joint review");
    auto check = J::parse(raw);
    require(check.at("task") == "joint_check" && check.at("verified") == false &&
                digest(bytes(source)) == check.at("source_sha256") &&
                digest(bytes(dir / "source.json")) == check.at("source_sha256") &&
                digest(bytes(dir / "joint.json")) == check.at("joint_sha256"),
            "review source mismatch");
    auto native = read(dir);
    int count = 0;
    for (auto &row : check.at("projections")) {
        auto folder = dir / ("view-" + std::to_string(count++));
        auto body = bytes(folder / "projection.json");
        require(digest(body) == row.at("sha256"), "projection record changed");
        auto saved = J::parse(body);
        auto view = replay(native, saved.at("request"), source, job);
        vector<uchar> pixels;
        require(cv::imencode(".png", view.overlay, pixels), "overlay encoding failed");
        view.data["overlay_sha256"] = digest(string(pixels.begin(), pixels.end()));
        require(view.data == saved && digest(bytes(folder / "overlay.png")) == saved.at("overlay_sha256"),
                "projection replay mismatch");
    }
    return {{"task", "joint_readback"},
            {"matched", count},
            {"verified", false},
            {"blockers", check.at("blockers")}};
}
J packCheck(const fs::path &input, const fs::path &config, const fs::path &dest, Job &job) {
    return pack(read(input), J::parse(bytes(config)), config.parent_path(), dest, job);
}
J pack(const J &run, const J &o, const fs::path &base, const fs::path &dest, Job &job) {
    require(!dest.filename().empty() && !fs::exists(dest), "use a new joint report directory");
    auto source = base / fs::u8path(o.at("source").get<string>());
    int index = o.value("segment", 0);
    auto &d = session(run, index);
    auto check = assess(run, o, base, job);
    auto original = bytes(source);
    auto cfg = J::parse(original);
    if (cfg.value("mode", "") == "sessions")
        cfg = J::parse(bytes(source.parent_path() /
                             fs::u8path(cfg.at("sessions").at(index).at("config").get<string>())));
    require(cfg == d.at("request"), "configuration does not match fitted session");
    auto tmp = dest;
    tmp += ".tmp-" + std::to_string(cv::getTickCount());
    require(fs::create_directories(tmp), "cannot stage joint package");
    try {
        auto body = run.dump();
        check["joint_sha256"] = digest(body);
        check["source_sha256"] = digest(original);
        check["segment"] = index;
        writeFile(tmp / "joint.json", body);
        writeFile(tmp / "joint.sha256", digest(body));
        writeFile(tmp / "source.json", original);
        int count = 0;
        for (auto &[id, c] : d.at("cameras").items()) {
            if (c.at("direct") != true)
                continue;
            auto request = select(d, id, c, index);
            if (request.is_null()) {
                check["blockers"].push_back("no_both_held/" + id);
                continue;
            }
            auto r = replay(run, request, source, job);
            auto name = "view-" + std::to_string(count++);
            auto dir = tmp / name;
            writeProjection(r, dir, job);
            auto &row = r.data;
            check["projections"].push_back({{"folder", name},
                                            {"sha256", digest(bytes(dir / "projection.json"))},
                                            {"camera_id", id},
                                            {"sequence", row.at("sequence")},
                                            {"scan", row.at("scan")},
                                            {"speed_m_s", row.at("speed_m_s")},
                                            {"edge_rms_px", row.at("edge_rms_px")},
                                            {"edge_groups", row.at("edge_groups")},
                                            {"stats", row.at("stats")}});
        }
        check["evidence_complete"] = check.at("blockers").empty();
        auto report = check.dump(2);
        writeFile(tmp / "report.json", report);
        writeFile(tmp / "report.sha256", digest(report));
        require(readCheck(tmp, source, job).at("matched") == count, "incomplete projection readback");
        publishDirectory(tmp, dest, job);
        return check;
    } catch (...) {
        std::error_code ec;
        fs::remove_all(tmp, ec);
        throw;
    }
}
} // namespace studio::lvi
