#include "RigBundle.hpp"
#include "RigConstraints.hpp"
#include "core/CalibrationService.hpp"
#include "io/PublishDirectory.hpp"
#include <ceres/rotation.h>
namespace studio {
using namespace mono;
using namespace rig;
namespace {
struct Reprojection {
    V x;
    P uv;
    int model;
    template <class T> bool operator()(const T *board, const T *cam, const T *k, T *e) const {
        T point[] = {T(x[0]), T(x[1]), T(x[2])}, root[3], local[3];
        ceres::AngleAxisRotatePoint(board, point, root);
        for (int i = 0; i < 3; i++)
            root[i] += board[i + 3];
        ceres::AngleAxisRotatePoint(cam, root, local);
        for (int i = 0; i < 3; i++)
            local[i] += cam[i + 3];
        if (!proj(model, k, local, e))
            return false;
        e[0] -= uv.x;
        e[1] -= uv.y;
        return true;
    }
};
using Cost = ceres::AutoDiffCostFunction<Reprojection, 2, 6, 6, 9>;
constexpr double huber = 1.5;
struct Progress : ceres::IterationCallback {
    Job &job;
    explicit Progress(Job &j) : job(j) {}
    ceres::CallbackReturnType operator()(const ceres::IterationSummary &) override {
        return job.cancel ? ceres::SOLVER_ABORT : ceres::SOLVER_CONTINUE;
    }
};
struct Bundle {
    Dataset data;
    std::map<string, Pose> cameraFromRoot;
    std::map<string, Pose> rootFromBoard;
    Variables vars;
    J report;
    void optimize(const string &ref, const J &priors, Job &job) {
        ceres::Problem problem;
        vars.configure(problem, data, ref, priors);
        for (auto &[sensor, cam] : cameraFromRoot) {
            problem.AddParameterBlock(cam.a.data(), 6);
            if (sensor == ref)
                problem.SetParameterBlockConstant(cam.a.data());
        }
        for (auto &group : data.fit) {
            job.check();
            auto &board = rootFromBoard[group.id];
            struct Guess {
                Pose relative;
                double weight;
            };
            vector<Guess> seeds;
            for (auto &[id, o] : group.views) {
                auto &cam = cameraFromRoot.at(id);
                seeds.push_back(
                    {compose(inverse(cam), *o.pose), double(o.view.p.size()) / (1 + o.rms * o.rms)});
                auto &k = data.cameras.at(id);
                for (size_t i = 0; i < o.view.p.size(); i++) {
                    auto cost = new Cost(new Reprojection{o.view.x[i], o.view.p[i], k.m});
                    problem.AddResidualBlock(cost, new ceres::HuberLoss(huber), board.a.data(), cam.a.data(),
                                             k.a.data());
                }
            }
            board = center(seeds);
        }
        job.check("多目联合优化");
        ceres::Solver::Options options;
        options.max_num_iterations = 100;
        options.linear_solver_type = ceres::DENSE_SCHUR;
        options.function_tolerance = 1e-12;
        Progress progress(job);
        options.callbacks.push_back(&progress);
        ceres::Solver::Summary summary;
        ceres::Solve(options, &problem, &summary);
        job.check();
        require(summary.termination_type == ceres::CONVERGENCE && summary.IsSolutionUsable(),
                summary.BriefReport());
        report["solver"] = {{"initial_cost", summary.initial_cost},
                            {"final_cost", summary.final_cost},
                            {"huber_px", huber},
                            {"iterations", summary.iterations.size()},
                            {"stop", "convergence"},
                            {"prior_sigma", priors}};
    }
    void evaluate(Job &job) {
        int n = int(vars.columns.size());
        cv::Mat reduced = cv::Mat::zeros(n, n, CV_64F);
        double total = 0;
        size_t count = 0;
        for (auto &group : data.fit) {
            job.check();
            auto &board = rootFromBoard.at(group.id);
            int rows = 0;
            for (auto &[id, o] : group.views)
                rows += int(2 * o.view.p.size());
            cv::Mat nuisance(rows, 6, CV_64F), shared = cv::Mat::zeros(rows, n, CV_64F);
            J item = {{"group_id", group.id}, {"matrix", matrix(board)}};
            int offset = 0;
            for (auto &[id, o] : group.views) {
                auto &cam = cameraFromRoot.at(id);
                auto &k = data.cameras.at(id);
                const double *blocks[] = {board.a.data(), cam.a.data(), k.a.data()};
                auto local = compose(cam, board);
                double ss = 0;
                int robust = 0;
                J points = J::array();
                for (size_t i = 0; i < o.view.p.size(); i++) {
                    auto &view = o.view;
                    V ray;
                    require(k.ray(view.p[i], ray) && ray.dot(local.rot() * view.x[i] + local.t()) > 0,
                            "invalid ray after bundle adjustment");
                    Cost cost(new Reprojection{view.x[i], view.p[i], k.m});
                    double b[12], c[12], intrinsic[18], e[2];
                    double *jac[] = {b, c, intrinsic};
                    require(cost.Evaluate(blocks, e, jac), "invalid derivative at solution");
                    double err = std::hypot(e[0], e[1]);
                    double weight = err > huber ? std::sqrt(huber / err) : 1.;
                    robust += err > huber;
                    ss += err * err;
                    points.push_back({{"id", view.ids[i]}, {"du", e[0]}, {"dv", e[1]}});
                    for (int d = 0; d < 2; d++, offset++) {
                        for (int col = 0; col < 6; col++) {
                            nuisance.at<double>(offset, col) = weight * b[6 * d + col];
                            if (vars.poseOffset.count(id))
                                shared.at<double>(offset, vars.poseOffset.at(id) + col) =
                                    weight * c[6 * d + col];
                        }
                        for (auto &[param, col] : vars.intrinsics[id])
                            shared.at<double>(offset, col) = weight * intrinsic[9 * d + param];
                    }
                }
                total += ss;
                count += o.view.p.size();
                item["views"][id] = {{"frame_id", o.view.id},  {"index", o.index},
                                     {"reversed", o.flipped},  {"rms_px", std::sqrt(ss / o.view.p.size())},
                                     {"downweighted", robust}, {"residuals_px", std::move(points)}};
            }
            // Project the rig columns onto the complement of this group's board motion.
            cv::Mat projection;
            require(cv::solve(nuisance, shared, projection, cv::DECOMP_SVD), "board elimination failed");
            cv::Mat independent = shared - nuisance * projection;
            reduced += independent.t() * independent;
            report["boards"].push_back(std::move(item));
        }
        report["pixels"] = count;
        report["rms_px"] = std::sqrt(total / count);
        report["data_information"] = vars.information(reduced, false);
        report["posterior_information"] = vars.information(reduced, true);
        report["rank_deficient"] = report.at("data_information").at("rank") != n;
        for (auto &[id, pose] : cameraFromRoot) {
            report["poses"][id] = matrix(inverse(pose));
            report["profiles"][id]["parameters"] = data.cameras.at(id).params();
        }
    }
};
} // namespace
J solveRig(const J &snapshot, const string &ref, bool review, const Options &opts, const J &priors,
           Job &job) {
    Bundle bundle;
    bundle.data = collect(snapshot, review, opts, job);
    auto graph = initialize(bundle.data, ref, opts, job);
    require(graph.at("components") == 1, "disconnected camera graph: cannot compute cross-component poses");
    for (auto &[id, node] : graph.at("nodes").items())
        bundle.cameraFromRoot.emplace(id, inverse(decode(node.at("matrix"))));
    bundle.report = {{"schema_version", 2},
                     {"task", "rig_bundle"},
                     {"mode", review ? "dataset_review" : "calibration"},
                     {"reference", ref},
                     {"unit", "m"},
                     {"pose_direction", "camera_to_reference"},
                     {"board_direction", "board_to_reference"},
                     {"rig_digest", digest(snapshot.dump())},
                     {"target", snapshot.at("target")},
                     {"association", snapshot.at("association")},
                     {"input_profiles", snapshot.at("profiles")},
                     {"profiles", snapshot.at("profiles")},
                     {"initialization", std::move(graph)},
                     {"status", review ? "nominal_scale_sync_unknown" : "requires_hardware_review"}};
    bundle.optimize(ref, priors, job);
    job.check("计算残差与弱方向");
    bundle.evaluate(job);
    return std::move(bundle.report);
}
void saveRig(const J &result, const fs::path &output, Job &job) {
    job.check();
    auto dest = fs::absolute(output).lexically_normal();
    require(!dest.filename().empty() && !fs::exists(dest) && result.at("task") == "rig_bundle",
            "choose a new bundle directory");
    auto tmp = dest;
    tmp += ".tmp-" + std::to_string(cv::getTickCount());
    if (!fs::create_directories(tmp))
        throw std::runtime_error("cannot stage rig bundle");
    try {
        auto raw = result.dump(2);
        writeFile(tmp / "bundle.json", raw);
        writeFile(tmp / "bundle.sha256", digest(raw));
        auto check = J::parse(bytes(tmp / "bundle.json"));
        require(check == result, "bundle readback mismatch");
        for (auto &p : check.at("poses"))
            decode(p);
        publishDirectory(tmp, dest, job);
    } catch (...) {
        std::error_code ec;
        fs::remove_all(tmp, ec);
        throw;
    }
}
} // namespace studio
