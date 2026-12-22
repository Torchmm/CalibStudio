#pragma once
#include "ViSolver.hpp"
#include "trajectory/ImuFactors.hpp"
namespace studio::vi {
using namespace trajectory;
using Mat = Eigen::Matrix3d;
inline Vec3 vector3(const mono::J &r) {
    return Vec3(r.at(0).get<double>(), r.at(1).get<double>(), r.at(2).get<double>());
}
inline Vec3 vector3(const mono::V &r) {
    return {r[0], r[1], r[2]};
}
inline mono::J xyz(Vec3 v) {
    return {v.x(), v.y(), v.z()};
}
struct Frame {
    int id;
    Ns time;
    Quatd wc;
    Vec3 position;
    const mono::J *corners;
    int slot = -1;
};
struct Member {
    std::string id, reason;
    mono::Camera k;
    Quatd rc;
    Vec3 t;
    double shift = 0;
    Ns lo = 0, hi = 0;
    bool shared = false;
    std::vector<Frame> train, held, score;
};
struct Installation {
    Quatd ic;
    std::vector<Member> others;
    Vec3 lever = Vec3::Zero();
    double shift = 0;
    Vec3 gravity = Vec3::Zero(), bg = Vec3::Zero(), ba = Vec3::Zero();
};
struct Settings {
    Ns step, biasStep, lo, hi;
    Noise gyro, acc;
    Penalty vision, angular, force;
    double pixel;
    int iterations;
    bool fixed;
};
using Frames = std::vector<Frame>;
void attachRig(mono::J &, const mono::J &, const mono::fs::path &, const ImuChannel &, mono::Job &);
void prepareRig(Installation &, const mono::J &, const Settings &, const Frames &, const Frames &);
void summarizeRig(mono::J &, const Installation &, const mono::J &);
mono::J initialize(Installation &, const Frames &, const ImuChannel &, double g);
void interpolate(Spline &, const Installation &, const Frames &);
mono::J adjust(Installation &, const Frames &, const Frames &, const mono::Camera &, const ImuChannel &,
               const Settings &, bool, mono::Job &);
} // namespace studio::vi
