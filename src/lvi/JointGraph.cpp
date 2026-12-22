#include "JointProblem.hpp"
namespace studio::lvi {
using rig::require;
void JointProblem::evaluate(ceres::Problem &problem, Spline &path, J &summary, Job &job) {
    int pass = summary.at("pass");
    bool final = pass + 1 == passes;
    summary["release"] = !pass ? "trajectory" : pass == 1 ? "geometry" : "clocks";
    summary["T_I_C"] = rig::matrix(mount());
    summary["camera_ms"] = shift * 1000;
    struct Stats {
        Ns first = INT64_MAX, last = INT64_MIN;
        int n = 0, rows = 0, nz = 0;
        double cost = 0;
    };
    std::map<string, Stats> stats;
    std::map<double *, int> index;
    J names = J::array(), rows = J::array();
    auto label = [&](double *p, string name) {
        if (!index.count(p)) {
            index[p] = int(names.size());
            names.push_back(name);
        }
    };
    for (int j = 0; j < path.grid.controls; j++) {
        label(path.q[j].coeffs().data(), "rotation/" + std::to_string(j));
        label(path.p[j].data(), "position/" + std::to_string(j));
    }
    label(ic.coeffs().data(), "R_I_C");
    label(t.data(), "t_I_C");
    label(&shift, "camera_shift");
    for (auto &m : members)
        if (!m.train.empty() && !m.shared)
            label(&m.shift, "time/" + m.id);
    for (auto &[id, p] : landmarks)
        label(p.data(), "landmark/" + std::to_string(id));
    std::set<ceres::ResidualBlockId> known;
    for (auto &r : factors)
        known.insert(r.block);
    vector<ceres::ResidualBlockId> blocks;
    problem.GetResidualBlocks(&blocks);
    int walk = 0;
    for (auto b : blocks)
        if (!known.count(b))
            factors.push_back({b, "bias_walk", 0, walk++});
    std::map<int, std::set<string>> seen;
    int counter = 0;
    for (auto &f : factors) {
        if (counter++ % 256 == 0)
            job.check();
        auto &s = stats[f.role];
        s.first = std::min(s.first, f.time);
        s.last = std::max(s.last, f.time);
        int n = problem.GetCostFunctionForResidualBlock(f.block)->num_residuals();
        double cost = 0.;
        vector<double *> params, ptrs;
        vector<vector<double>> derivatives;
        if (final) {
            problem.GetParameterBlocksForResidualBlock(f.block, &params);
            int i = 0;
            int mountStart = 0;
            if (f.role == "laser")
                for (auto p : params) {
                    if (!index.count(p) || index.at(p) >= path.grid.controls * 2)
                        break;
                    ++mountStart;
                }
            for (auto p : params) {
                if (!index.count(p)) {
                    if (f.role == "laser") {
                        int j = i - mountStart;
                        require(j >= 0 && j <= 4, "unexpected laser factor layout");
                        const char *fields[] = {"R_I_L", "t_I_L", "laser_shift", "plane_normal",
                                                "plane_offset"};
                        label(p, j < 3 ? string(fields[j])
                                       : string(fields[j]) + "/" + std::to_string(names.size()));
                    } else if (f.role == "accel" && i == 10)
                        label(p, "gravity");
                    else
                        label(p, f.role + "/node/" + std::to_string(names.size()));
                }
                ++i;
                int cols = problem.IsParameterBlockConstant(p) ? 0 : problem.ParameterBlockTangentSize(p);
                derivatives.emplace_back(cols * n, 0.);
                ptrs.push_back(cols ? derivatives.back().data() : nullptr);
            }
        }
        require(problem.EvaluateResidualBlock(f.block, true, &cost, nullptr, final ? ptrs.data() : nullptr) &&
                    std::isfinite(cost),
                "invalid joint factor");
        s.n++;
        s.rows += n;
        s.cost += cost;
        if (!final)
            continue;
        vector<int> nonzero, connected;
        for (size_t i = 0; i < params.size(); i++) {
            int k = index.at(params[i]);
            connected.push_back(k);
            auto &v = derivatives[i];
            if (!std::any_of(v.begin(), v.end(), [](double a) { return std::abs(a) > 1e-10; }))
                continue;
            nonzero.push_back(k);
            s.nz++;
            if (k < path.grid.controls * 2)
                seen[k].insert(f.role);
        }
        rows.push_back({f.role, f.index, f.time, connected, nonzero});
    }
    J modalities = J::object();
    for (auto &[role, s] : stats) {
        modalities[role] = {{"count", s.n},     {"rows", s.rows}, {"begin_ns", s.first},
                            {"end_ns", s.last}, {"cost", s.cost}, {"cost_per_row", s.cost / s.rows}};
        if (final)
            modalities[role]["nonzero_blocks"] = s.nz;
    }
    summary["modalities"] = modalities;
    if (final) {
        vector<int> common;
        for (auto &[id, s] : seen)
            if (s.count("camera") && s.count("laser") && s.count("accel") && s.count("gyro"))
                common.push_back(id);
        graph = {{"shared_controls", common.size()},
                 {"shared_ids", common},
                 {"parameters", std::move(names)},
                 {"columns", {"role", "index", "sensor_ns", "connected", "nonzero"}},
                 {"blocks", std::move(rows)},
                 {"modalities", modalities}};
    }
}
} // namespace studio::lvi
