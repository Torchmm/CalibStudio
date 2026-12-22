#pragma once
#include "vi/ViSolver.hpp"
#include "rig/RigGeometry.hpp"
#include "rig/TargetPose.hpp"
#include "time/Diagnostics.hpp"
namespace {
using namespace mono;
using namespace studio;
R ori(double t) {
    return Pose({.25 * std::sin(3 * t), .16 * std::cos(5 * t), .21 * std::sin(6 * t + .08 * t * t)}, {})
        .rot();
}
V pos(double t) {
    return {.075 * std::sin(4 * t), .12 * std::cos(3 * t), -.95 + .09 * std::sin(6 * t)};
}
V g(.3, 9.798, -.28), bg(.003, -.002, .001), ba(.01, -.008, .02);
Pose ic({.04, -.07, .12}, {.054, .035, -.025});
J trial(bool pure, bool fixed, int rigMode = 0) {
    double delay = .0075;
    Job job;
    ImuChannel imu;
    imu.info = {{"id", "imu"}, {"sha256", "math-test"}};
    imu.acceleration = true;
    imu.gyroLimit = 12.;
    VisualMotion board;
    g *= 9.80665 / norm(g);
    for (int i = 0; i <= 1600; i++) {
        double t = .005 * i, h = .0001;
        ImuRow r;
        r.time = i * 5000000LL;
        r.gyro = bg + rig::logRotation(ori(t - h).t() * ori(t + h)) / (2 * h);
        V acc = pure ? V{} : (pos(t - h) + pos(t + h) - 2 * pos(t)) / (h * h);
        r.accel = ba + ori(t).t() * (acc - g);
        imu.rows.push_back(r);
    }
    diagnose(imu, job);
    Camera k = camera("pinhole_radtan", {{"fx", 300.},
                                         {"fy", 300.},
                                         {"cx", 320.},
                                         {"cy", 240.},
                                         {"k1", 0},
                                         {"k2", 0},
                                         {"p1", 0},
                                         {"p2", 0},
                                         {"k3", 0}});
    Pose previous;
    for (int i = 1; i < 160; i++) {
        double t = i * .05 + delay;
        Ns stamp = i * 50000000LL;
        auto cw = rig::inverse(rig::compose({rig::logRotation(ori(t)), pure ? pos(0.) : pos(t)}, ic));
        View v;
        J rows = J::array();
        for (int j = 0; j < 16; j++) {
            V x((j % 4 - 1.5) * .08, (j / 4 - 1.5) * .08, 0.);
            V p = cw.rot() * x + cw.t();
            P uv(320. + 300 * p[0] / p[2], 240. + 300 * p[1] / p[2]);
            v.p.push_back(uv);
            v.x.push_back(x);
            rows.push_back({j, x[0], x[1], x[2], uv.x, uv.y});
        }
        auto candidates = estimateBoardPose(k, 640, 480, v, job);
        if (candidates.empty())
            throw std::runtime_error("board pose");
        auto measured = candidates.front().pose;
        board.frames.push_back({{"sequence", i},
                                {"time_ns", stamp},
                                {"T_camera_board", rig::matrix(measured)},
                                {"observations", rows}});
        if (i > 1)
            board.rates.push_back(
                {stamp - 50000000, stamp, rig::logRotation(previous.rot() * measured.rot().t()) / .05});
        previous = measured;
    }
    auto lag = searchLag(imu, board, J::object(), job);
    auto seed = vi::align(lag, imu, job);
    seed["timing"] = std::move(lag);
    if (rigMode) {
        J members = J::array();
        for (int c = 1; c <= 3; ++c) {
            Pose rc(V(0, .012 * c, 0), V(.03 * c, 0, 0));
            J extra = {{"id", "cam" + std::to_string(c)},
                       {"T_R_C", rig::matrix(rc)},
                       {"clock", c == 3 ? "independent" : "shared"},
                       {"clock_evidence", "unit-test simultaneous exposures"},
                       {"initial_ms", c == 3 ? -2. : 0.}};
            if (rigMode == 2) {
                extra["profile"] = {{"schema_version", 1},
                                    {"model", "pinhole_radtan"},
                                    {"image_size", {640, 480}},
                                    {"parameters", k.params()}};
                for (auto &ref : board.frames) {
                    int n = ref.at("sequence");
                    if (n % (5 + c) == 0)
                        continue;
                    auto pose = rig::compose(rig::inverse(rc), rig::decode(ref.at("T_camera_board")));
                    J obs = ref;
                    obs["T_camera_board"] = rig::matrix(pose);
                    if (c == 3)
                        obs["time_ns"] = ref["time_ns"].get<Ns>() + 10000000LL;
                    for (auto &row : obs["observations"]) {
                        V point(row[1].get<double>(), row[2].get<double>(), 0.);
                        auto xyz = pose.rot() * point + pose.t();
                        row[4] = 320 + 300 * xyz[0] / xyz[2];
                        row[5] = 240 + 300 * xyz[1] / xyz[2];
                    }
                    extra["frames"].push_back(std::move(obs));
                }
            }
            members.push_back(std::move(extra));
        }
        seed["rig"] = {{"reference", "cam0"}, {"members", members}};
    }
    J options = {{"step_ms", 20},
                 {"noise",
                  {{"source", "user"},
                   {"units", "SI"},
                   {"dt_s", .005},
                   {"axis_order", {"gx", "gy", "gz", "ax", "ay", "az"}},
                   {"N", {.00016, .00016, .00016, .0028, .0028, .0028}},
                   {"K", {.000022, .000022, .000022, .00086, .00086, .00086}}}}};
    if (fixed)
        options["fixed_ms"] = delay * 1000;
    return vi::solveMotion(seed, k, imu, options, job);
}
} // namespace
