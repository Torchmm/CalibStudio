#include "CalibrationService.hpp"
#include <algorithm>
#include "storage/ProjectStore.hpp"
#include "storage/DependencyGraph.hpp"
namespace studio {
using namespace mono;
Request loadProjectInput(const fs::path &project, Job &job) {
    job.check("核对工程与来源");
    auto path = fs::absolute(project);
    if (J::parse(bytes(path)).value("schema_version", 0) != 2)
        throw std::invalid_argument("migrate the V1 project before running");
    auto snapshot = readMono(path);
    published(path.parent_path(), digest(snapshot.dump()));
    Request input;
    RunSet previous;
    if (!restore(snapshot, input, previous, path.parent_path()) || !previous.finalModel.empty() ||
        needsDetection(input))
        throw std::invalid_argument("stale input or reviewed project");
    checkFiles(input, job);
    for (auto &frame : input.frames)
        if (frame.id != digest(frame.path).substr(0, 16) || frame.hash.empty())
            throw std::invalid_argument("invalid source frame " + frame.id);
    for (auto &[model, result] : previous.runs)
        if (result.ok() && result.doc.value("source", "") != "real_images")
            throw std::invalid_argument("non-image snapshot");
    return input;
}

J inspectMono(const Request &input, const vector<string> &ids) {
    auto split = checkedSplit(input, ids);
    J parameters = J::object();
    auto requested = input.options.value("locks", vector<string>{});
    for (auto &id : ids) {
        auto index = std::find(models.begin(), models.end(), id) - models.begin();
        auto &all = names.at(index);
        std::set<string> locks;
        for (auto &name : requested) {
            if (std::find(all.begin(), all.end(), name) == all.end() || !locks.insert(name).second)
                throw std::invalid_argument("invalid lock: " + name + " for " + id);
        }
        if (index == 0 && !input.options.value("estimate_k3_radtan", true))
            locks.insert("k3");
        if (input.options.contains("initial"))
            camera(id, input.options.at("initial"));
        parameters[id] = {{"estimated", all.size() - locks.size()}, {"locked", locks}, {"order", all}};
    }
    return {{"phase", "ready"},
            {"task", "mono"},
            {"input_hash", key(input)},
            {"parameters", parameters},
            {"split", split},
            {"pose_dof", 6 * split.at("fit").size()},
            {"board", boardJson(input.board)},
            {"pose", "T_C_B"},
            {"length_unit", "m"},
            {"image_unit", "px"},
            {"initialization", input.options.contains("initial") ? "assisted" : "auto"}};
}
RunSet solveMono(const Request &r, const vector<string> &models, const string &final, Job &job) {
    job.check("检查输入");
    inspectMono(r, models);
    checkFiles(r, job);
    if (r.options.contains("seed"))
        cv::setRNGSeed(r.options.at("seed"));
    job.check("自动标定");
    auto result = calibrate(r, models, final, job);
    checkFiles(r, job);
    job.check("完成评估");
    return result;
}
} // namespace studio
