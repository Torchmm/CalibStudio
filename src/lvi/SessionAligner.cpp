#include "JointInitializer.hpp"
#include "vi/ViState.hpp"
namespace studio::lvi {
using namespace trajectory;
using rig::require;
namespace {
struct Match {
    Pose relative;
    double weight;
    int id;
    Ns time;
};
V asVector(const Vec3 &x) {
    return {x[0], x[1], x[2]};
}
Pose pose(Quatd q, Vec3 t) {
    return {asVector(logSO3(q)), asVector(t)};
}
double angle(const Pose &a, const Pose &b) {
    return norm(rig::logRotation(a.rot() * b.rot().t())) * 180. / CV_PI;
}
} // namespace
J alignSessions(const J &visual, const J &laser, const ImuChannel &imu, Job &job) {
    require(visual.at("usable") == true && laser.at("usable") == true, "front end rejected");
    auto &lag = visual.at("timing");
    require(lag.at("sha256") == laser.at("imu_digest") && lag.at("sha256") == imu.info.at("sha256"),
            "different reference IMU streams");
    require(lag.at("segments") == 1 && laser.at("timing").at("segments") == 1,
            "split source restarts before aligning");
    auto &poses = laser.at("trajectory");
    Ns dc = std::llround(visual.at("delta_ms").get<double>() * 1.e6);
    Ns dl = std::llround(laser.at("delta_ms").get<double>() * 1.e6);
    Ns begin = std::max(imu.rows.front().time, addNs(poses.front().at("stamp_ns"), dl));
    Ns end = std::min(imu.rows.back().time, addNs(poses.back().at("stamp_ns"), dl));
    auto curve = li::curveFromSeed(laser, rig::decode(laser.at("T_I_L")), dl,
                                   laser.at("request").value("step_ms", 40));
    vi::Installation s;
    vi::Mat rotation;
    for (int i = 0; i < 3; i++)
        rotation.row(i) = vi::vector3(visual.at("R_I_C")[i]).transpose();
    s.ic = Quatd(rotation);
    s.shift = dc * 1.e-9;
    vi::Frames train;
    J test = J::array();
    Ns a = lag.at("series").front().at("begin_ns"), b = lag.at("windows").back().at("last_ns");
    Ns hold = lag.at("series").back().at("end_ns");
    for (auto &v : lag.at("series"))
        if (v.at("split") == "holdout") {
            hold = v.at("begin_ns");
            break;
        }
    for (auto &f : lag.at("frames")) {
        if (!f.contains("T_camera_board"))
            continue;
        Ns t = f.at("time_ns"), corrected = addNs(t, dc);
        if (corrected < begin || corrected > end || t < a)
            continue;
        if (t > b) {
            if (t >= hold)
                test.push_back(f.at("sequence"));
            continue;
        }
        auto wc = rig::inverse(rig::decode(f.at("T_camera_board")));
        train.push_back({f.at("sequence"), t, expSO3(Vec3(wc.a[0], wc.a[1], wc.a[2])), vi::vector3(wc.t()),
                         &f.at("observations")});
    }
    require(train.size() >= 32 && subtractNs(train.back().time, train.front().time) >= 1500000000,
            "insufficient common motion support");
    auto linear = vi::initialize(s, train, imu, 9.80665);
    require(s.lever.norm() < 5. && linear.at("singular_ratio").get<double>() > 1.e-4,
            "weak visual lever initialization");
    vector<Match> matches;
    for (auto &f : train) {
        job.check();
        Ns t = addNs(f.time, dc);
        auto at = curve.at(t);
        require(bool(at), "missing LiDAR pose");
        // Both streams give a metric pose of the same IMU. No monocular scale fitting.
        Quatd bi = f.wc * s.ic.conjugate();
        auto bw = rig::compose(pose(bi, f.position - bi * s.lever), rig::inverse(pose(at->q, at->p)));
        matches.push_back({bw, 1., f.id, t});
    }
    auto median = rig::center(matches);
    vector<double> ar, tr;
    vector<Match> good;
    for (auto &m : matches) {
        ar.push_back(angle(m.relative, median));
        tr.push_back(norm(m.relative.t() - median.t()));
        if (ar.back() < 8. && tr.back() < .35)
            good.push_back(m);
    }
    require(good.size() >= 32 && good.size() * 4 >= matches.size() * 3,
            "motion mismatch between camera and LiDAR");
    auto bw = rig::center(good);
    auto gravity = vi::vector3(laser.at("translation").at("gravity_m_s2"));
    V g = bw.rot() * asVector(gravity);
    double tilt = std::acos(std::clamp(g.dot(asVector(s.gravity)) / (norm(g) * s.gravity.norm()), -1., 1.)) *
                  180 / CV_PI;
    require(tilt < 15, "gravity axes disagree");
    J ids = J::array();
    for (auto &f : good)
        ids.push_back(f.id);
    return {{"T_B_W", rig::matrix(bw)},
            {"T_I_C", rig::matrix(pose(s.ic, s.lever))},
            {"camera_linear", linear},
            {"scale", 1.},
            {"gravity_board", vi::xyz(s.gravity)},
            {"gravity_difference_deg", tilt},
            {"first_ns", good.front().time},
            {"last_ns", good.back().time},
            {"inliers", good.size()},
            {"total", matches.size()},
            {"median_m", rig::quantile(tr, .5)},
            {"median_deg", rig::quantile(ar, .5)},
            {"camera_ids", ids},
            {"held_camera_ids", test}};
}
} // namespace studio::lvi
