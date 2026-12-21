#include "core/CalibrationService.hpp"
#include <Eigen/Geometry>
namespace mono {
void writeFile(fs::path path, string s) {
    std::ofstream file(path, std::ios::binary);
    file << s;
    file.close();
    if (!file)
        throw std::runtime_error("write failed " + path.u8string());
}
static string quote(string s) {
    string v = "\"";
    for (char c : s) {
        v += c;
        if (c == '"')
            v += c;
    }
    return v + '"';
}
static string val(J j) {
    return j.is_null() ? "" : j.dump();
}
void correct(const J &d, fs::path input, fs::path out, double fov, double yaw, double pitch) {
    auto k = loadCamera(d);
    auto im = image(input);
    if (im.empty() || d.at("image_size") != J({im.cols, im.rows}))
        throw std::invalid_argument("image size");
    auto mask = out;
    mask += ".mask.png";
    auto config = out;
    config += ".map.json";
    for (auto path : {out, mask, config})
        if (fs::exists(path))
            throw std::runtime_error("output exists");
    if (out.has_parent_path())
        fs::create_directories(out.parent_path());
    auto map = rectifyMap(k, im.cols, im.rows, fov, yaw, pitch,
                          d.value("options", J::object()).value("circle_radius", 0.));
    saveImage(out, map.apply(im));
    saveImage(mask, map.mask);
    writeFile(config, map.spec.dump(2));
}
static void details(const Run &a, const Request &r, fs::path dir, J d) {
    std::ostringstream poses, corners, frames, html;
    poses << std::setprecision(17) << "frame_id,split,fold,qx,qy,qz,qw,tx_m,ty_m,tz_m\n";
    corners << std::setprecision(17)
            << "frame_id,split,corner_id,u_obs,v_obs,u_pred,v_pred,used_in_fit,exclusion_reason,du,dv,norm_"
               "px,fold,valid\n";
    frames
        << std::setprecision(17)
        << "frame_id,relative_path,group_id,split,status,corners,rms_px,p95,unique_cells,tilt_deg,reason\n";
    html << "<!doctype html><meta charset=utf-8><title>CalibStudio</title><style>body{font:15px "
            "sans-serif;margin:4%}meter{width:35%}</style><h1>CalibStudio · "
         << d["model"] << "</h1>" << d["run_id"] << " · " << d["status"]
         << "<p>缺少设备级策略。请补拍未覆盖区域并独立验证实物尺度。</p><pre>" << d["parameters"].dump(2)
         << "</pre>";
    if (d["quality"].contains("measurement_roi")) {
        const auto &roi = d.at("quality").at("measurement_roi");
        html << "<h2>测量区 · 原图像素 " << roi.at("xywh")
             << "</h2><p>左上角 x、y、宽、高，右边界和下边界不计入。仅用于诊断，不参与选模与验收。</p>"
                "<table cellpadding=6><tr><th>分组<th>有效帧<th>有效点 / 输入点<th>无效点<th>中位数 (px)"
                "<th>RMS (px)<th>P95 (px)<th>最大值 (px)</tr>";
        for (string split : {"fit", "select", "holdout"}) {
            html << "<tr><td>" << split;
            if (!roi.contains(split)) {
                html << "<td colspan=7>未打开</tr>";
                continue;
            }
            auto &s = roi.at(split);
            html << "<td>" << s.at("frames").size() << "<td>" << s.at("points") << " / " << s.at("input")
                 << "<td>" << s.at("invalid");
            for (string metric : {"median", "rms_px", "p95", "max"})
                html << "<td>" << (s.at(metric).is_null() ? "未验证" : val(s.at(metric)));
            html << "</tr>";
        }
        html << "</table>";
    }
    for (auto &[split, e] : a.eval) {
        html << "<h2>" << split << " · " << e.summary["points"] << " 点 · RMS " << e.summary["rms_px"]
             << " px · 外圈 P95 " << e.summary["edge"]["p95"] << "</h2>";
        for (auto &[key, p] : e.poses) {
            auto rot = p.rot();
            Eigen::Quaterniond q(Eigen::Map<Eigen::Matrix<double, 3, 3, Eigen::RowMajor>>(rot.val));
            poses << key.first << "," << split << "," << key.second << "," << q.x() << "," << q.y() << ","
                  << q.z() << "," << q.w() << "," << p.a[3] << "," << p.a[4] << "," << p.a[5] << "\n";
        }
        for (auto &v : e.points) {
            corners << v.id << "," << split << "," << v.corner << "," << v.obs.x << "," << v.obs.y << ",";
            if (v.valid)
                corners << v.pred.x << "," << v.pred.y << "," << (split == "fit") << ",,"
                        << v.pred.x - v.obs.x << "," << v.pred.y - v.obs.y << "," << norm(v.pred - v.obs);
            else
                corners << ",,0,domain_or_pose,,,";
            corners << "," << v.fold << "," << v.valid << "\n";
        }
    }
    for (auto &f : r.frames) {
        auto j = d[f.split]["frames"][f.id];
        int unique = 0;
        for (auto &cell : d["quality"]["coverage"]["cells"])
            if (cell["frames"] == J::array({f.id}))
                unique++;
        J angle;
        auto it = a.eval.find(f.split);
        if (it != a.eval.end())
            for (auto &[idx, p] : it->second.poses)
                if (idx.first == f.id)
                    angle = acos(std::min(1., abs(p.rot()(2, 2)))) * 180 / CV_PI;
        frames << f.id << "," << quote(f.path) << "," << quote(f.group) << "," << f.split << ","
               << (f.active() ? "active" : "excluded") << "," << f.uv.size() << "," << val(j["rms_px"]) << ","
               << val(j["p95"]) << "," << unique << "," << val(angle) << ","
               << quote(f.enabled ? f.reason : "disabled") << "\n";
        if (j["rms_px"].is_number())
            html << "<p>" << f.id << " " << f.split << " <meter max=2 value=" << j["rms_px"] << "></meter> "
                 << j["rms_px"] << " px</p>";
        for (int i = 0; i < int(f.uv.size()); i++)
            if (!f.active() || f.excluded.count(i) || !a.eval.count(f.split))
                corners << f.id << "," << f.split << "," << i << "," << f.uv[i].x << "," << f.uv[i].y
                        << ",,,0,"
                        << (!f.active()           ? "inactive"
                            : f.excluded.count(i) ? "excluded"
                                                  : "unopened")
                        << ",,,,,0\n";
    }
    writeFile(dir / "frames.csv", frames.str());
    writeFile(dir / "corners.csv", corners.str());
    writeFile(dir / "poses.csv", poses.str());
    writeFile(dir / "report.html", html.str());
}
void publish(const RunSet &set, const Request &r, fs::path out, Job &job, bool images, double fov, double yaw,
             double pitch) {
    job.check();
    if (key(r) != set.fingerprint)
        throw std::runtime_error("stale result");
    if (fs::exists(out))
        throw std::runtime_error("output exists");
    auto tmp = out;
    tmp += ".tmp-" + std::to_string(cv::getTickCount());
    if (!fs::create_directories(tmp))
        throw std::runtime_error("temporary directory unavailable");
    try {
        J index = {{"run_id", set.id},
                   {"fingerprint", set.fingerprint},
                   {"recommendation", set.recommended},
                   {"final", set.finalModel}};
        std::ostringstream manifest, det, cmp;
        manifest << "relative_path,group_id,split,enabled\n";
        det << "frame_id,path,sha256,width,height,channels,bits,exif_orientation,method,cached,points,"
               "sharpness,brightness,area,cx,cy,reason\n";
        cmp << "model,status,input,valid,invalid,common_rms,edge_p95,fair,time_s,reason\n";
        for (auto &f : r.frames) {
            job.check();
            if (!f.hash.empty() && digest(bytes(r.root / fs::u8path(f.path))) != f.hash)
                throw std::runtime_error("changed image " + f.path);
            manifest << quote(f.path) << "," << quote(f.group) << "," << f.split << "," << f.enabled << "\n";
            det << f.id << "," << quote(f.path) << "," << f.hash << "," << f.w << "," << f.h << ","
                << f.channels << "," << f.depth << "," << f.orientation << "," << f.method << "," << f.cached
                << "," << f.uv.size() << "," << f.sharp << "," << f.light << "," << f.area << ","
                << f.center.x << "," << f.center.y << "," << quote(f.reason) << "\n";
        }
        for (auto &[id, a] : set.runs) {
            job.check();
            if (std::find(models.begin(), models.end(), id) == models.end() ||
                (a.doc.contains("parameters") &&
                 (!a.ok() || a.doc.at("model") != id || a.doc.at("observation_key") != set.fingerprint)))
                throw std::runtime_error("inconsistent result");
            auto dir = tmp / id;
            fs::create_directory(dir);
            auto d = a.doc;
            index["status"][id] = d["status"];
            writeFile(dir / "solver.json", a.log.dump(2));
            cmp << id << "," << d["status"].get<string>() << ",";
            if (!a.ok()) {
                writeFile(dir / "failure.json", d.dump(2));
                cmp << ",,,,,,," << quote(d["reason"]) << "\n";
                continue;
            }
            for (string x : {"input", "points", "invalid"})
                cmp << val(d["select"][x]) << ",";
            cmp << val(d["common"]["rms_px"]) << "," << val(d["common"]["edge"]["p95"]) << ","
                << d["common"]["fair"] << "," << d["elapsed_s"] << ",\n";
            if (!r.measurement.empty())
                d["quality"]["measurement_roi"] = regionStats(r, a.eval);
            writeFile(dir / "result.json", d.dump(2));
            writeFile(dir / "result.yaml", d.dump(2));
            writeFile(dir / "quality.json", d["quality"].dump(2));
            details(a, r, dir, d);
            auto loaded = loadCamera(J::parse(bytes(dir / "result.json")));
            if (loaded.params() != a.seed.k.params())
                throw std::runtime_error("roundtrip failed");
            if (images || r.options.value("rectify", false))
                for (auto &f : r.frames)
                    if (f.active()) {
                        job.check();
                        correct(d, r.root / fs::u8path(f.path), dir / "rectified" / (f.id + ".png"),
                                images ? fov : r.options.value("hfov_deg", 90.), yaw, pitch);
                    }
        }
        writeFile(tmp / "run.json", index.dump(2));
        writeFile(tmp / "run.log", index.dump(2));
        J config = {{"board", boardJson(r.board)}, {"options", r.options}, {"models", index["status"]}};
        if (!r.measurement.empty())
            config["measurement_roi"] = regionBounds(r.measurement);
        writeFile(tmp / "resolved_config.json", config.dump(2));
        writeFile(tmp / "manifest.csv", manifest.str());
        writeFile(tmp / "detection.csv", det.str());
        writeFile(tmp / "comparison.csv", cmp.str());
        job.check();
        fs::rename(tmp, out);
    } catch (...) {
        std::error_code ec;
        fs::remove_all(tmp, ec);
        throw;
    }
}
} // namespace mono
