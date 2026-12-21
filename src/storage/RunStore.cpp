#include "RunStore.hpp"
#include "ProjectStore.hpp"
#include "DependencyGraph.hpp"
#include <algorithm>

#include "io/PublishDirectory.hpp"
namespace studio {
using namespace mono;
namespace {
string readChecked(const fs::path &file) {
    std::ifstream f(file, std::ios::binary);
    if (!f)
        throw std::runtime_error("cannot read " + file.filename().u8string());
    string content((std::istreambuf_iterator<char>(f)), {});
    if (f.bad() || content.size() != fs::file_size(file))
        throw std::runtime_error("short read");
    return content;
}
void validId(const string &id) {
    auto pos = id.find('-');
    if (!pos || pos == string::npos || pos > 20 || id.size() != pos + 11 ||
        id.find_first_not_of("0123456789") != pos ||
        id.find_first_not_of("0123456789abcdef", pos + 1) != string::npos)
        throw std::runtime_error("invalid mono run ID");
}
J inventory(const fs::path &folder) {
    if (fs::is_symlink(folder) || !fs::is_directory(folder))
        throw std::runtime_error("missing run directory");
    J files = J::object();
    for (auto &entry : fs::recursive_directory_iterator(folder)) {
        if (entry.is_symlink())
            throw std::runtime_error("linked run content");
        if (entry.is_directory())
            continue;
        auto name = entry.path().lexically_relative(folder).generic_u8string();
        if (!entry.is_regular_file())
            throw std::runtime_error("non-file in run");
        if (name != "checksums.json")
            files[name] = digest(readChecked(entry.path()));
    }
    return files;
}
J sources(const Request &r) {
    J list = J::array();
    for (auto &f : r.frames)
        list.push_back({{"id", f.id},
                        {"path", f.path},
                        {"sha256", f.hash},
                        {"enabled", f.enabled},
                        {"excluded", f.excluded}});
    return list;
}
struct Evidence {
    string hash, state;
};
Evidence verify(const fs::path &folder, const string &id, const Request &r) {
    validId(id);
    auto files = inventory(folder);
    if (fs::is_symlink(folder / "checksums.json"))
        throw std::runtime_error("linked manifest");
    auto text = readChecked(folder / "checksums.json");
    if (files != J::parse(text))
        throw std::runtime_error("run checksum mismatch");
    for (auto name : {"solver.jsonl", "report.html", "validation.json", "environment.json", "split.json",
                      "manifest.csv", "detection.csv"})
        if (!files.contains(name))
            throw std::runtime_error(string("missing ") + name);
    auto meta = J::parse(readChecked(folder / "run.json"));
    auto req = J::parse(readChecked(folder / "request.json"));
    if (meta.at("run_id") != id || meta.at("fingerprint") != key(r) ||
        req.at("input_hash") != meta.at("fingerprint") || req.at("run_id") != id ||
        req.at("task") != "mono" || req.at("options") != r.options || req.at("board") != boardJson(r.board) ||
        J::parse(readChecked(folder / "source_manifest.json")) != sources(r))
        throw std::runtime_error("run does not match frozen project inputs");
    bool usable = false;
    if (!meta.at("status").is_object() || meta.at("status").empty())
        throw std::runtime_error("empty result");
    for (auto &[model, status] : meta.at("status").items()) {
        if (std::find(models.begin(), models.end(), model) == models.end())
            throw std::runtime_error("bad camera model");
        if (status == "failed") {
            if (!files.contains(model + "/failure.json"))
                throw std::runtime_error("missing failure");
            continue;
        }
        auto result = J::parse(readChecked(folder / model / "result.json"));
        if (result.at("run_id") != id + "-" + model ||
            result.at("observation_key") != meta.at("fingerprint") || result.at("status") != status ||
            result.at("model") != model || !files.contains(model + "/corners.csv"))
            throw std::runtime_error("inconsistent result");
        loadCamera(result);
        usable = true;
    }
    return {digest(text), usable ? "evaluated" : "failed"};
}
fs::path runRoot(const fs::path &dir) {
    auto runs = dir / "runs";
    if (fs::is_symlink(runs))
        throw std::runtime_error("linked runs root");
    return runs;
}
} // namespace

void copyPublished(const fs::path &from, const fs::path &to) {
    auto current = J::parse(readChecked(to / "project.json"));
    auto versions = published(to, current.at("mono_sha256"));
    if (versions.empty())
        return;
    Request input;
    RunSet previous;
    restore(current.at("mono"), input, previous, to);
    for (auto &[id, hash] : versions) {
        validId(id);
        auto src = runRoot(from) / id, dest = runRoot(to) / id;
        if (verify(src, id, input).hash != hash)
            throw std::runtime_error("invalid archived run");
        fs::create_directories(dest.parent_path());
        fs::copy(src, dest, fs::copy_options::recursive);
        if (verify(dest, id, input).hash != hash)
            throw std::runtime_error("archive readback failed");
    }
}

J recoverRuns(const fs::path &project) {
    auto dir = fs::absolute(project).parent_path();
    auto root = runRoot(dir);
    auto snapshot = readMono(project);
    auto hash = digest(snapshot.dump());
    auto known = published(dir, hash);
    J failed = J::array();
    J recovered = J::array(), invalid = J::array(), incomplete = J::array(), available = J::array();
    Request input;
    RunSet previous;
    bool fresh = restore(snapshot, input, previous, dir);
    if (fs::exists(root))
        for (auto &entry : fs::directory_iterator(root)) {
            auto id = entry.path().filename().u8string();
            if (id[0] == '.') {
                incomplete.push_back(id);
                continue;
            }
            auto found = known.find(id);
            try {
                if (!fresh)
                    throw std::runtime_error("changed project inputs");
                auto checked = verify(entry.path(), id, input);
                if (found != known.end()) {
                    if (found->second != checked.hash)
                        throw std::runtime_error("registered digest mismatch");
                } else if (indexRun(dir, hash, id, checked.hash, checked.state))
                    recovered.push_back(id);
                (checked.state == "failed" ? failed : available).push_back(id);
            } catch (const std::exception &e) {
                invalid.push_back({{"run_id", id}, {"reason", e.what()}});
            }
            known.erase(id);
        }
    for (auto &[id, _] : known)
        invalid.push_back({{"run_id", id}, {"reason", "missing run directory"}});
    return {{"recovered", recovered},
            {"invalid", invalid},
            {"incomplete", incomplete},
            {"available", available},
            {"failed", failed}};
}

J publishRun(const fs::path &project, const Request &input, const RunSet &result, const J &environment,
             Job &job) {
    validId(result.id);
    auto dir = fs::absolute(project).parent_path();
    auto snap = readMono(project);
    auto hash = digest(snap.dump());
    if (snap.at("key") != result.fingerprint || result.fingerprint != key(input))
        throw std::runtime_error("changed input fingerprint");
    auto root = runRoot(dir), output = root / result.id, tmp = root / (".partial-" + result.id);
    fs::create_directories(root);
    if (fs::exists(output) || fs::exists(tmp))
        throw std::runtime_error("duplicate run");
    job.check("写入运行证据");
    publish(result, input, tmp, job);
    try {
        J split = J::object(), validation = J::object(), ids = J::array();
        for (auto &f : input.frames)
            split[f.split].push_back(f.id);
        std::ostringstream lines, html;
        html << "<!doctype html><meta charset=utf-8><title>CalibStudio</title><h1>" << result.id << "</h1>";
        for (auto &[model, a] : result.runs) {
            ids.push_back(model);
            validation[model] = {{"status", a.doc.at("status")},
                                 {"holdout", a.doc.value("holdout", J(nullptr))}};
            lines << J{{"model", model}, {"solver", a.log}}.dump() << "\n";
            html << "<p><a href=\"" << model << "/" << (a.ok() ? "report.html" : "failure.json") << "\">"
                 << model << "</a></p>";
        }
        J request = {{"schema_version", 2},
                     {"task", "mono"},
                     {"run_id", result.id},
                     {"input_hash", result.fingerprint},
                     {"models", ids},
                     {"options", input.options},
                     {"board", boardJson(input.board)}};
        writeFile(tmp / "request.json", request.dump(2));
        writeFile(tmp / "environment.json", environment.dump(2));
        writeFile(tmp / "source_manifest.json", sources(input).dump(2));
        writeFile(tmp / "split.json", split.dump(2));
        writeFile(tmp / "validation.json", validation.dump(2));
        writeFile(tmp / "report.html", html.str());
        writeFile(tmp / "solver.jsonl", lines.str());
        writeFile(tmp / "checksums.json", inventory(tmp).dump(2));
        auto checked = verify(tmp, result.id, input);
        checkFiles(input, job);
        job.check();
        if (fs::exists(output))
            throw std::runtime_error("output already exists");
        publishDirectory(tmp, output, job);
        // From here on the directory is immutable, even if the transaction fails.
        indexRun(dir, hash, result.id, checked.hash, checked.state);
        return {{"run_id", result.id}, {"state", checked.state}, {"path", output.generic_u8string()}};
    } catch (...) {
        std::error_code ec;
        fs::remove_all(tmp, ec);
        throw;
    }
}
} // namespace studio
