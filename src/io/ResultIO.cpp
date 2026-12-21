#include "core/CalibrationService.hpp"
#include <Eigen/Geometry>
#include "io/PublishDirectory.hpp"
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
string uncertaintyHtml(const J &d) {
    std::ostringstream out;
    out << "<h2>内参不确定度 · 局部线性估计</h2>";
    const auto &quality = d.at("quality");
    if (!quality.contains("uncertainty") || !quality.at("uncertainty").is_object())
        return out.str() + "<p>该工程未记录协方差。</p>";
    auto &u = quality.at("uncertainty");
    out << "<p>自由参数 " << u.at("order").size() << "　局部秩 " << u.at("rank") << "　残差自由度 "
        << u.at("dof") << "　降权点 " << u.at("downweighted") << "</p>";
    if (!u.at("available").get<bool>()) {
        static const std::map<string, string> reasons = {
            {"all_locked", "全部内参已锁定"},
            {"rank_deficient", "局部雅可比秩不足"},
            {"insufficient_dof", "残差自由度不足"},
            {"bound_active", "自由参数触及求解边界"},
            {"huber_active", "部分角点被 Huber 损失降权，普通最小二乘的噪声假设不适用"}};
        auto it = reasons.find(u.value("reason", ""));
        return out.str() + "<p>无法估计 · " + (it == reasons.end() ? "噪声或方差无法可靠计算" : it->second) +
               "</p>";
    }
    auto order = u.at("order").get<vector<string>>();
    const auto &sd = u.at("stddev");
    const auto &cov = u.at("covariance");
    out << std::setprecision(6) << "<p>单坐标噪声 σ ≈ " << u.at("sigma_px").get<double>()
        << " px。仅使用拟合点，假设误差独立同方差，板几何及锁定内参精确。未计系统误差。</p>"
           "<table cellspacing='0' cellpadding='4' width='100%'><tr><th>参数</th><th>拟合值</th>"
           "<th>标准差 (1σ)</th><th>单位</th><th>相关性最强的参数</th><th>相关系数</th></tr>";
    const auto &keys = names.at(camera(d.at("model"), d.at("parameters")).m);
    if (std::any_of(order.begin(), order.end(),
                    [&](const string &k) { return std::find(keys.begin(), keys.end(), k) == keys.end(); }))
        throw std::invalid_argument("unknown covariance parameter");
    for (size_t i = 0; i < order.size(); ++i) {
        auto &name = order[i];
        double stdev = sd.at(name);
        double peak = 0;
        string partner;
        for (size_t j = 0; j < order.size(); ++j)
            if (i != j) {
                double rho = cov.at(i).at(j).get<double>() / (stdev * sd.at(order[j]).get<double>());
                if (partner.empty() || std::abs(rho) > std::abs(peak)) {
                    peak = rho;
                    partner = order[j];
                }
            }
        out << "<tr align='center'><td>" << name << "</td><td>" << d.at("parameters").at(name).get<double>()
            << "</td><td><b>" << stdev << "</b></td><td>"
            << (std::find(keys.begin(), keys.end(), name) - keys.begin() < 4 ? "px" : "无量纲") << "</td>";
        if (partner.empty())
            out << "<td>—</td><td>—</td>";
        else
            out << "<td>" << partner << "</td><td>" << peak << "</td>";
        out << "</tr>";
    }
    out << "</table><p>相关系数接近 ±1 表示两项高度耦合。建议补拍不同距离、倾角和边缘位置的标定板。"
           "完整协方差矩阵见 quality.json。</p>";
    return out.str();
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
         << "</pre>" << uncertaintyHtml(d);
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
             double pitch, bool saveProject) {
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
        if (saveProject)
            writeFile(tmp / "project.json", projectData(r, set, fs::absolute(out)).dump());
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
        publishDirectory(tmp, out, job);
    } catch (...) {
        std::error_code ec;
        fs::remove_all(tmp, ec);
        throw;
    }
}
} // namespace mono
