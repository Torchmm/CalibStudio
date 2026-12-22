#include "KalibrIO.hpp"
#include "core/CalibrationService.hpp"
#include "rig/RigGeometry.hpp"
#include "io/PublishDirectory.hpp"
namespace studio::kalibr {
using namespace mono;
namespace {
void check(bool ok, const string &msg) {
    if (!ok)
        throw std::invalid_argument(msg);
}
J readVi(const fs::path &path) {
    auto raw = bytes(path / "vi.json");
    check(digest(raw) == bytes(path / "vi.sha256"), "VI digest mismatch");
    J d = J::parse(raw);
    check(d.at("task") == "vi_solve" || d.at("task") == "rig_vi_solve", "unknown VI task");
    return d;
}
void publish(const fs::path &path, string name, const J &doc, Job &job) {
    check(!path.filename().empty() && !fs::exists(path), "new exchange directory required");
    auto temp = path;
    temp += ".tmp-" + std::to_string(cv::getTickCount());
    check(fs::create_directories(temp), "cannot stage exchange");
    try {
        auto raw = doc.dump(2);
        writeFile(temp / name, raw);
        check(J::parse(bytes(temp / name)) == doc, "exchange readback failure");
        writeFile(temp / (name + ".sha256"), digest(raw));
        publishDirectory(temp, path, job);
    } catch (...) {
        std::error_code ec;
        fs::remove_all(temp, ec);
        throw;
    }
}
J axisScalar(const J &noise, const string &name, int i) {
    auto a = noise.at(name);
    check(a.at(i) == a.at(i + 1) && a.at(i) == a.at(i + 2), "Kalibr requires isotropic IMU coefficients");
    return a.at(i);
}
Pose extrinsic(const J &d) {
    auto &m = d.at("T_cam_imu");
    check(m.is_array() && m.size() == 4 && m.at(3) == J::array({0, 0, 0, 1}), "invalid T_cam_imu");
    for (auto &row : m)
        check(row.size() == 4, "expected homogeneous matrix");
    return rig::inverse(rig::decode(m));
}
} // namespace
J exportCamera(const Camera &k, int w, int h, const Pose &ic, double ms) {
    check(w > 0 && h > 0 && std::isfinite(ms), "invalid resolution or time shift");
    string model = "pinhole", distortion = "none";
    J params = J::array(), coeffs = J::array();
    if (k.m < 2) {
        check(k.m == 1 || k.a[8] == 0., "Kalibr radtan cannot represent nonzero k3");
        distortion = k.m ? "equidistant" : "radtan";
        for (int i = 4; i < 8; i++)
            coeffs.push_back(k.a[i]);
    } else {
        check(k.m == 2 || k.m == 3, "unsupported camera");
        model = k.m == 2 ? "ds" : "eucm";
        params.push_back(k.a[4]);
        params.push_back(k.a[5]);
    }
    for (int i = 0; i < 4; i++)
        params.push_back(k.a[i]);
    return {{"camera_model", model},          {"intrinsics", params},
            {"distortion_model", distortion}, {"distortion_coeffs", coeffs},
            {"resolution", {w, h}},           {"T_cam_imu", rig::matrix(rig::inverse(ic))},
            {"timeshift_cam_imu", ms * .001}};
}
Camera parseCamera(const J &d) {
    string model = d.at("camera_model"), dist = d.at("distortion_model");
    auto &c = d.at("distortion_coeffs"), &v = d.at("intrinsics"), &sz = d.at("resolution");
    check(c.is_array() && v.is_array() && sz.is_array() && sz.size() == 2 && sz[0].is_number_integer() &&
              sz[1].is_number_integer() && sz[0] > 0 && sz[1] > 0,
          "invalid camera arrays");
    Camera k;
    if (model == "pinhole") {
        check((dist == "radtan" || dist == "equidistant") && c.size() == 4 && v.size() == 4,
              "unsupported pinhole distortion model or count");
        k.m = dist == "radtan" ? 0 : 1;
        for (int i = 0; i < 4; i++) {
            k.a[i] = v[i];
            k.a[i + 4] = c[i];
        }
    } else {
        check((model == "ds" || model == "eucm") && dist == "none" && c.empty() && v.size() == 6,
              "unsupported projection");
        k.m = model == "ds" ? 2 : 3;
        k.a[4] = v[0];
        k.a[5] = v[1];
        for (int i = 0; i < 4; i++)
            k.a[i] = v[i + 2];
    }
    P uv;
    check(k.project({0., 0., 1.}, uv), "invalid calibration");
    return camera(models.at(k.m), k.params());
}
J exchange(const fs::path &dir, const fs::path &dest, Job &job) {
    auto vi = readVi(dir);
    check(vi.at("usable").get<bool>(), "only reviewed numerical candidates may be compared");
    auto &seed = vi.at("seed");
    auto &config = seed.at("request");
    auto &source = config.at("channels").at(0);
    check(source.value("gyro_unit", "rad/s") == "rad/s" && source.value("accel_unit", "m/s2") == "m/s2" &&
              source.value("time_unit", "ns") == "ns" && !source.contains("columns"),
          "canonical SI stream required for bag export");
    auto &board = config.at("camera").at("target");
    check(config.at("camera").at("layout") == "kalibr" && board.at("kind") == "aprilgrid" &&
              board.at("dictionary") == "36h11" && board.value("first_id", 0) == 0,
          "requires native Kalibr Aprilgrid 36h11 from ID zero");
    double size = board.at("feature_mm");
    J target = {{"target_type", "aprilgrid"},
                {"tagCols", board.at("cols")},
                {"tagRows", board.at("rows")},
                {"tagSize", board.value("measured_feature_mm", size) * .001},
                {"tagSpacing", board.contains("gap_ratio") ? board.at("gap_ratio").get<double>()
                                                           : board.at("gap_mm").get<double>() / size}};
    J chain, inputs = J::array();
    std::optional<Pose> previous;
    auto append = [&](string id, const J &spec, const J &result, const J &frames) {
        string key = "cam" + std::to_string(inputs.size());
        auto pose = rig::decode(result.at("T_I_C"));
        auto &profile = spec.at("profile"), &sz = profile.at("image_size");
        auto cam = exportCamera(loadCamera(profile), sz.at(0), sz.at(1), pose, result.at("delta_ms"));
        cam["rostopic"] = "/" + key + "/image_raw";
        if (previous)
            cam["T_cn_cnm1"] = rig::matrix(rig::compose(rig::inverse(pose), *previous));
        previous = pose;
        chain[key] = cam;
        J photos = J::array();
        for (auto &f : frames)
            photos.push_back(
                {{"path", f.at("path")}, {"stamp_ns", f.at("time_ns")}, {"sha256", f.at("sha256")}});
        inputs.push_back(
            {{"id", id}, {"key", key}, {"timing", spec.at("timing")}, {"frames", std::move(photos)}});
    };
    append(vi.value("reference", "cam0"), config.at("camera"), vi, seed.at("timing").at("frames"));
    if (vi.contains("cameras")) {
        int i = 0;
        for (auto &m : config.at("rig").at("members")) {
            string id = m.at("id");
            auto &r = vi.at("cameras").at(id);
            if (r.at("direct").get<bool>())
                append(id, m.at("camera"), r, seed.at("rig").at("members")[i].at("frames"));
            i++;
        }
    }
    auto &noise = vi.at("options").at("noise");
    J imu = {{"rostopic", "/imu0"},
             {"update_rate", 1. / noise.at("dt_s").get<double>()},
             {"gyroscope_noise_density", axisScalar(noise, "N", 0)},
             {"gyroscope_random_walk", axisScalar(noise, "K", 0)},
             {"accelerometer_noise_density", axisScalar(noise, "N", 3)},
             {"accelerometer_random_walk", axisScalar(noise, "K", 3)}};
    J doc = {{"schema_version", 2},
             {"task", "kalibr_exchange"},
             {"native_sha256", bytes(dir / "vi.sha256")},
             {"chain", chain},
             {"target", target},
             {"imu", imu},
             {"sources", inputs},
             {"imu_path", config.at("channels").at(0).at("path")},
             {"imu_sha256", seed.at("timing").at("sha256")}};
    publish(dest, "exchange.json", doc, job);
    return {{"cameras", chain.size()}, {"task", "kalibr_exchange"}};
}
J compare(const fs::path &dir, const fs::path &external, const fs::path &dest, Job &job) {
    auto native = readVi(dir);
    auto raw = bytes(external / "external.json");
    check(bytes(external / "external.sha256") == digest(raw), "external digest mismatch");
    auto ref = J::parse(raw);
    check(ref.at("task") == "kalibr_external", "invalid reference");
    J deltas;
    auto &request = native.at("seed").at("request");
    auto compareOne = [&](string id, const J &row, const J &spec) {
        auto &cam = ref.at("chain").at(id);
        check(spec.at("profile").at("image_size") == cam.at("resolution"), "resolution mismatch");
        auto externalCamera = parseCamera(cam), own = loadCamera(spec.at("profile"));
        auto prior = extrinsic(cam), now = rig::decode(row.at("T_I_C"));
        double maxPixel = 0;
        int count = 0;
        for (int i = -6; i <= 6; ++i)
            for (int j = -4; j <= 4; ++j) {
                V ray(i * .12, j * .12, 1.);
                P a, b;
                if (!externalCamera.project(ray, a) || !own.project(ray, b))
                    continue;
                maxPixel = std::max(maxPixel, norm(a - b));
                ++count;
            }
        check(count > 0, "no common projection domain");
        J delta = nullptr;
        if (cam.contains("timeshift_cam_imu"))
            delta = row.at("delta_ms").get<double>() - cam.at("timeshift_cam_imu").get<double>() * 1000.;
        deltas[id] = {{"angle_deg", norm(rig::logRotation(now.rot() * prior.rot().t())) * 180. / CV_PI},
                      {"lever_difference_mm", norm(now.t() - prior.t()) * 1000.},
                      {"native_minus_reference_ms", delta},
                      {"projection_max_px", maxPixel},
                      {"probe_rays", count},
                      {"external_T_I_C", rig::matrix(prior)}};
    };
    auto &spec = request.at("camera");
    auto id = native.value(
        "reference",
        spec.value("sensor_id",
                   fs::u8path(spec.at("timing").get<string>()).parent_path().filename().u8string()));
    check(!id.empty(), "declare matching camera sensor_id");
    compareOne(id, native, request.at("camera"));
    if (native.contains("cameras"))
        for (auto &m : request.at("rig").at("members")) {
            auto name = m.at("id").get<string>();
            auto &r = native.at("cameras").at(name);
            if (r.at("direct").get<bool>())
                compareOne(name, r, m.at("camera"));
        }
    J result = {{"schema_version", 2},
                {"task", "kalibr_compare"},
                {"native_sha256", bytes(dir / "vi.sha256")},
                {"external_sha256", digest(raw)},
                {"cameras", deltas},
                {"summary", ref.at("summary")},
                {"direction", "t_imu=t_camera+delta"}};
    publish(dest, "comparison.json", result, job);
    return result;
}
} // namespace studio::kalibr
