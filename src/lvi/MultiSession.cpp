#include "JointProblem.hpp"
#include <random>
#include "core/CalibrationService.hpp"
#include "trajectory/SparseSolve.hpp"
namespace studio::lvi {
using rig::require;
void JointProblem::identify(ParametersByName &map) {
    map["R_I_C"] = ic.coeffs().data();
    map["t_I_C"] = t.data();
    map["camera"] = &shift;
    for (auto &m : members)
        if (!m.train.empty() && !m.shared)
            map["member/" + m.id] = &m.shift;
}
namespace {
struct Segment {
    fs::path base;
    J cfg, source;
    ceres::Problem *problem = nullptr;
    li::Extension::ParametersByName named;
};
string sensorKey(const Segment &segment, const string &key) {
    if (key == "camera" || key == "laser") {
        string epoch = segment.source.at(key + "_epoch");
        require(!epoch.empty(), "explicit clock epoch required");
        return key + "/" + epoch;
    }
    if (key.rfind("member/", 0) == 0) {
        auto epochs = segment.source.value("member_epochs", J::object());
        return key + "/" + epochs.value(key.substr(7), segment.cfg.at("session").get<string>());
    }
    return key;
}
// Capture the independent fits before sharing any variables. Resample entire
// recordings, not points or knots. The spread is not a deployment tolerance.
J resample(const vector<Segment> &segments) {
    J result = {{"method", "recording bootstrap of independent pre-pool estimates"},
                {"seed", 7319},
                {"draws", 1000},
                {"recordings", segments.size()},
                {"independence_confirmed", false},
                {"verified", false},
                {"groups", J::object()}};
    std::map<string, vector<double>> samples;
    for (auto &s : segments) {
        for (auto &[label, p] : s.named) {
            if (s.problem->IsParameterBlockConstant(p))
                continue;
            auto key = sensorKey(s, label);
            int n = s.problem->ParameterBlockSize(p);
            if (n == 1) {
                samples[key + "_ms"].push_back(*p * 1000);
                continue;
            }
            trajectory::Vec3 value;
            if (n == 4) {
                auto start = segments.front().named.at(label);
                auto q = Eigen::Map<const trajectory::Quatd>(p);
                auto ref = Eigen::Map<const trajectory::Quatd>(start);
                value = trajectory::logSO3(trajectory::Quatd(q * ref.conjugate())) * (180. / CV_PI);
                key += "_relative_deg";
            } else {
                value = Eigen::Map<const trajectory::Vec3>(p) * 1000.;
                key += "_mm";
            }
            for (int i = 0; i < 3; i++)
                samples[key + "." + string(1, "xyz"[i])].push_back(value[i]);
        }
    }
    for (auto &[name, values] : samples) {
        J row = {{"independent_fit_values", values}, {"mean_interval_95", nullptr}};
        if (values.size() >= 2) {
            std::mt19937 rng(7319);
            vector<double> means;
            for (int j = 0; j < 1000; j++) {
                double mean = 0;
                for (size_t k = 0; k < values.size(); k++)
                    mean += values[rng() % values.size()] / values.size();
                means.push_back(mean);
            }
            std::sort(means.begin(), means.end());
            row["mean_interval_95"] = {means[24], means[974]};
        }
        result["groups"][name] = row;
    }
    return result;
}
// Borrow the final local residuals while their owners, losses and manifolds remain
// alive. Parameter pointers are reused only for shared mounts and matching epochs.
J merge(vector<Segment> &segments, int iterations, Job &job) {
    ceres::Problem::Options o;
    o.cost_function_ownership = ceres::DO_NOT_TAKE_OWNERSHIP;
    o.loss_function_ownership = ceres::DO_NOT_TAKE_OWNERSHIP;
    o.manifold_ownership = ceres::DO_NOT_TAKE_OWNERSHIP;
    ceres::Problem global(o);
    std::map<string, double *> shared;
    std::map<double *, double *> replicas;
    J sources = J::array();
    for (auto &segment : segments) {
        auto &local = *segment.problem;
        std::map<double *, string> names;
        J keys = J::object();
        for (auto &[name, p] : segment.named) {
            names[p] = sensorKey(segment, name);
            keys[name] = names[p];
        }
        vector<double *> values;
        local.GetParameterBlocks(&values);
        int anchors = 0;
        for (double *original : values) {
            int n = local.ParameterBlockSize(original);
            auto x = original;
            if (names.count(original)) {
                auto [it, inserted] = shared.emplace(names.at(original), original);
                x = it->second;
                if (!inserted) {
                    require(global.ParameterBlockSize(x) == n && global.IsParameterBlockConstant(x) ==
                                                                     local.IsParameterBlockConstant(original),
                            "clock mode changed within epoch");
                    if (n == 1 && local.IsParameterBlockConstant(original))
                        require(std::abs(*x - *original) < 1.e-10, "conflicting fixed clock");
                    replicas[original] = x;
                }
            }
            if (x == original) {
                global.AddParameterBlock(x, n, const_cast<ceres::Manifold *>(local.GetManifold(x)));
                if (local.IsParameterBlockConstant(x)) {
                    global.SetParameterBlockConstant(x);
                    anchors++;
                }
            }
            if (n == 1 && names.count(original)) {
                auto low =
                    std::max(local.GetParameterLowerBound(original, 0), global.GetParameterLowerBound(x, 0));
                auto high =
                    std::min(local.GetParameterUpperBound(original, 0), global.GetParameterUpperBound(x, 0));
                require(low < high, "incompatible shared time windows; split reboot epochs");
                global.SetParameterLowerBound(x, 0, low);
                global.SetParameterUpperBound(x, 0, high);
                *x = std::clamp(*x, low, high);
            }
        }
        vector<ceres::ResidualBlockId> blocks;
        local.GetResidualBlocks(&blocks);
        for (auto b : blocks) {
            vector<double *> p;
            local.GetParameterBlocksForResidualBlock(b, &p);
            for (auto &x : p)
                if (replicas.count(x))
                    x = replicas.at(x);
            global.AddResidualBlock(
                const_cast<ceres::CostFunction *>(local.GetCostFunctionForResidualBlock(b)),
                const_cast<ceres::LossFunction *>(local.GetLossFunctionForResidualBlock(b)), p);
        }
        sources.push_back({{"session", segment.cfg.at("session")},
                           {"variables", keys},
                           {"residual_blocks", blocks.size()},
                           {"constants", anchors}});
    }
    auto summary = minimize(global, iterations, job);
    for (auto &[original, x] : replicas)
        std::copy_n(x, global.ParameterBlockSize(x), original);
    summary["segments"] = std::move(sources);
    summary["parameter_blocks"] = global.NumParameterBlocks();
    summary["residual_blocks"] = global.NumResidualBlocks();
    summary["scope"] = "pooled final linearization with session-local maps and trajectories";
    return summary;
}
J geometry(const J &cfg) {
    J g = {{"profile", cfg.at("camera").at("profile")}};
    if (cfg.contains("rig")) {
        g["reference"] = cfg.at("rig").at("reference");
        for (auto &m : cfg.at("rig").at("members"))
            g["members"][m.at("id").get<string>()] = m.at("T_R_C");
    }
    return g;
}
} // namespace
J multiSession(const J &cfg, const fs::path &base, Job &job) {
    auto &requests = cfg.at("sessions");
    require(requests.is_array() && requests.size() >= 2 && requests.size() <= 8,
            "expected two to eight recording segments");
    auto id = cfg.at("rig_id").get<string>();
    require(!id.empty(), "installation identity required");
    int iterations = cfg.value("iterations", 10);
    require(iterations > 0 && iterations <= 100, "invalid common iteration count");
    vector<Segment> list;
    std::set<string> unique, imus, clouds;
    for (auto &spec : requests) {
        require(spec.at("rig_id") == id, "mount changed across sessions");
        auto file = base / fs::u8path(spec.at("config").get<string>());
        auto parent = file.parent_path();
        auto request = J::parse(bytes(file));
        require(request.value("omit", "").empty() &&
                    unique.insert(request.at("session").get<string>()).second,
                "duplicate segment or ablation");
        require(list.empty() || geometry(list.front().cfg) == geometry(request),
                "camera geometry or calibration version mismatch");
        string imu =
            digest(bytes(parent / fs::u8path(request.at("channels").at(0).at("path").get<string>())));
        string laser = bytes(parent / fs::u8path(request.at("cloud").get<string>()) / "cloud.sha256");
        require(imus.insert(imu).second && clouds.insert(laser).second,
                "repeated raw stream across segments");
        list.push_back({parent, std::move(request), spec});
    }
    J output = J::array(), global, resampling;
    for (size_t i = 0; i < list.size(); i++)
        output.push_back(nullptr);
    // The bounded nested calls keep all final local problem lifetimes valid until
    // the one shared solve completes. Each unwinds through full local re-scoring.
    std::function<void(size_t)> run = [&](size_t i) {
        auto &s = list.at(i);
        job.check("准备联合采集段 " + s.cfg.at("session").get<string>());
        output[i] =
            solveOne(s.cfg, s.base, job, [&](ceres::Problem &p, li::Extension::ParametersByName names) {
                s.problem = &p;
                s.named = std::move(names);
                if (i + 1 < list.size())
                    run(i + 1);
                else {
                    resampling = resample(list);
                    global = merge(list, iterations, job);
                }
                return J{{"status", global.at("status")}, {"final_cost", global.at("final_cost")}};
            });
    };
    run(0);
    bool joint = true, usable = global.at("status") == "converged";
    for (auto &d : output) {
        joint = joint && d.at("joint") == true;
        usable = usable && d.at("usable") == true;
        require(d.at("T_I_C") == output.front().at("T_I_C") && d.at("T_I_L") == output.front().at("T_I_L"),
                "inconsistent shared geometry");
    }
    J out = {{"task", "lvi_solve"},
             {"schema_version", 2},
             {"joint", joint},
             {"kind", joint ? "joint_sessions" : "disconnected"},
             {"usable", usable && joint},
             {"verified", false},
             {"rig_id", id},
             {"status", usable && joint ? "converged" : "review_sessions"},
             {"global_fit", global},
             {"resampling", resampling},
             {"T_I_C", output.front().at("T_I_C")},
             {"T_I_L", output.front().at("T_I_L")},
             {"T_C_L", output.front().at("T_C_L")}};
    out["sessions"] = std::move(output);
    return out;
}
} // namespace studio::lvi
