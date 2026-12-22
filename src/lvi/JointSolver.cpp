#include "JointProblem.hpp"
namespace studio::lvi {
using rig::require;
J solve(const J &cfg, const fs::path &base, Job &job) {
    if (cfg.value("mode", "") == "sessions")
        return multiSession(cfg, base, job);
    return solveOne(cfg, base, job, {});
}
J solveOne(const J &cfg, const fs::path &base, Job &job, li::Extension::Join join) {
    bool natural = cfg.value("mode", "") == "natural";
    require(natural || cfg.value("mode", "") == "board",
            "joint optimization requires original hardware streams");
    auto init = initialize(cfg, base, job);
    require(init.at("kind") == "aligned_seed", "aligned seed required");
    auto laser = init.at("laser");
    if (!natural) {
        auto bw = rig::decode(init.at("alignment").at("T_B_W"));
        for (auto &row : laser.at("trajectory"))
            row["T_W_L"] = rig::matrix(rig::compose(bw, rig::decode(row.at("T_W_L"))));
        laser["translation"]["gravity_m_s2"] = init.at("alignment").at("gravity_board");
    }
    JointProblem problem(init);
    problem.join = std::move(join);
    auto out = li::solve(laser, base, job, &problem);
    auto a = std::move(out.at("additional_sensors"));
    out.erase("additional_sensors");
    out.update(a);
    auto ic = rig::decode(out.at("T_I_C")), il = rig::decode(out.at("T_I_L"));
    out["T_C_I"] = rig::matrix(rig::inverse(ic));
    out["T_C_L"] = rig::matrix(rig::compose(rig::inverse(ic), il));
    out["laser_ms"] = out.at("delta_ms");
    out["task"] = "lvi_solve";
    out["world"] = init.at("world");
    out["session"] = init.at("session");
    out["direction"] = "t_imu=t_laser+laser_ms=t_camera+camera_ms (ms)";
    bool joint = problem.omit.empty() && out.at("graph").at("shared_controls").get<int>() >= 12;
    out["joint"] = joint;
    out["omitted"] = problem.omit;
    out["kind"] = !problem.omit.empty() ? "ablation"
                  : joint               ? (natural ? "joint_natural" : "joint_board")
                                        : "disconnected";
    bool stable = out.at("iterations").back().at("status") == "converged";
    out["usable"] = joint && out.at("usable") == true && out.at("camera_boundary") == false && stable;
    out["status"] = !joint                     ? "not_joint"
                    : !stable                  ? "review_convergence"
                    : out.at("usable") == true ? "converged"
                                               : "weak_support";
    if (out.at("review_rig") == true) {
        out["usable"] = false;
        out["status"] = "review_rig";
    }
    for (auto &[id, row] : out.at("cameras").items()) {
        auto c = rig::decode(row.at("T_I_C"));
        row["T_C_L"] = rig::matrix(rig::compose(rig::inverse(c), il));
    }
    out["initializer"] = std::move(init);
    return out;
}
} // namespace studio::lvi
