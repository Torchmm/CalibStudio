#include "ProjectStore.hpp"
#include "streams/ImageSource.hpp"
#include "DependencyGraph.hpp"
#include "RunStore.hpp"
#include "core/CalibrationService.hpp"

#include "io/PublishDirectory.hpp"
namespace studio {
using namespace mono;

J readMono(const fs::path &file) {
    auto project = J::parse(bytes(file));
    if (!project.contains("schema_version") && project.at("version") == 1)
        return project;
    if (project.at("schema_version") != 2 || project.at("mono").at("version") != 1 ||
        digest(project.at("mono").dump()) != project.at("mono_sha256"))
        throw std::invalid_argument("invalid v2 project or checksum");
    return std::move(project.at("mono"));
}

static void rebase(J &snapshot, const fs::path &from, const fs::path &to) {
    Request input;
    RunSet result;
    // A changed source invalidates observations but must never erase historical data.
    restore(snapshot, input, result, from);
    auto path = input.root.lexically_normal();
    auto relative = path.lexically_relative(to);
    snapshot["root"] = (relative.empty() ? path : relative).generic_u8string();
}

static J publishSnapshot(const fs::path &, J, const string &, const fs::path &, const fs::path &, J);

J createFromSnapshot(const J &data, const fs::path &destination) {
    auto out = fs::absolute(destination).lexically_normal();
    if (fs::exists(out) || out.filename().empty())
        throw std::invalid_argument("expected new directory");
    return publishSnapshot(out, data, data.dump(), {}, {}, nullptr);
}

J migrate(const fs::path &legacy, const fs::path &destination) {
    auto src = fs::absolute(legacy).lexically_normal();
    auto out = fs::absolute(destination).lexically_normal();
    if (!fs::is_regular_file(src) || fs::exists(out) || out.filename().empty())
        throw std::invalid_argument("expected legacy JSON and new destination directory");
    auto raw = bytes(src);
    auto data = J::parse(raw);
    if (data.contains("schema_version") || data.at("version") != 1)
        throw std::invalid_argument("only v1 projects can be migrated");
    auto from = src.parent_path();
    rebase(data, from, out);
    if (data.contains("catalog"))
        data["catalog"] = relocateCatalog(data.at("catalog"), from, out);
    if (data.contains("A"))
        rebase(data.at("A"), from, out);
    if (data.contains("history")) {
        if (!data.at("history").is_array())
            throw std::invalid_argument("invalid version list");
        for (auto &item : data.at("history"))
            rebase(item, from, out);
    }
    return publishSnapshot(out, data, raw, {}, {}, nullptr);
}

J archive(const fs::path &project, const fs::path &destination, const fs::path &reconnect) {
    auto src = fs::absolute(project).lexically_normal();
    auto out = fs::absolute(destination).lexically_normal();
    if (fs::exists(out) || out.filename().empty())
        throw std::invalid_argument("expected new directory");
    auto data = readMono(src);
    auto raw = bytes(src.parent_path() / "backup/project.v1.json");
    auto envelope = J::parse(bytes(src));
    if (digest(raw) != envelope.at("source_sha256") || envelope.at("mono") != data)
        throw std::runtime_error("missing or corrupt migration backup");
    return publishSnapshot(out, data, raw, src.parent_path(), reconnect, std::move(envelope));
}

static J publishSnapshot(const fs::path &out, J data, const string &raw, const fs::path &base,
                         const fs::path &reconnect, J envelope) {
    bool bundle = !envelope.is_null();
    Job job;
    auto temp = out;
    temp += ".partial-" + std::to_string(cv::getTickCount());
    if (!fs::create_directories(temp))
        throw std::runtime_error("staging directory exists");
    try {
        if (bundle) {
            std::map<string, fs::path> alternatives;
            if (!reconnect.empty()) {
                for (auto &entry : fs::recursive_directory_iterator(reconnect)) {
                    if (entry.is_symlink() || !entry.is_regular_file())
                        continue;
                    alternatives.emplace(hashFile(entry.path(), job), entry.path());
                }
            }
            std::map<string, size_t> copied;
            std::map<string, fs::path> byHash;
            auto collect = [&](J &snap) {
                auto root = base / fs::u8path(snap.at("root").get<string>());
                J files = J::array();
                for (auto &f : snap.at("frames"))
                    files.push_back({f.at(1), f.at(2)});
                // Keep physical paths short on Windows. Deduplicate using the entire manifest digest.
                auto [it, first] = copied.emplace(digest(files.dump()), copied.size());
                auto folder = fs::path("raw") / std::to_string(it->second);
                snap["root"] = folder.generic_u8string();
                if (!first)
                    return;
                for (auto &f : snap.at("frames")) {
                    auto relative = fs::u8path(f.at(1).get<string>());
                    if (relative.empty() || relative.has_root_path() ||
                        relative.u8string().find(':') != string::npos ||
                        std::find(relative.begin(), relative.end(), fs::path("..")) != relative.end())
                        throw std::invalid_argument("archive requires paths within the source root");
                    auto file = root / relative;
                    auto hash = f.at(2).get<string>();
                    if (!fs::is_regular_file(file) || digest(bytes(file)) != hash) {
                        if (!alternatives.count(hash))
                            throw std::runtime_error("missing matching source: " + relative.u8string());
                        file = alternatives.at(hash);
                    }
                    byHash.emplace(hash, folder / relative);
                    auto dest = temp / folder / relative;
                    fs::create_directories(dest.parent_path());
                    fs::copy_file(file, dest);
                    if (digest(bytes(dest)) != hash)
                        throw std::runtime_error("source changed during archive");
                }
            };
            collect(data);
            if (data.contains("A"))
                collect(data.at("A"));
            if (data.contains("history"))
                for (auto &item : data.at("history"))
                    collect(item);
            if (data.contains("catalog")) {
                auto catalog = relocateCatalog(data.at("catalog"), base, {});
                std::map<string, string> videos;
                for (auto &row : catalog.at("files")) {
                    auto original = row.at("path").get<string>();
                    auto file = fs::u8path(original);
                    if (row.at("problem") != "") {
                        row["path"] = (fs::path("skipped") / file.filename()).generic_u8string();
                        continue;
                    }
                    auto hash = row.at("hash").get<string>();
                    if (!byHash.count(hash)) {
                        if (!fs::is_regular_file(file) || hashFile(file, job) != hash) {
                            if (!alternatives.count(hash))
                                throw std::runtime_error("missing catalog source: " + original);
                            file = alternatives.at(hash);
                        }
                        auto dest = fs::path("inputs") / std::to_string(byHash.size()) / file.filename();
                        fs::create_directories((temp / dest).parent_path());
                        fs::copy_file(file, temp / dest);
                        if (hashFile(temp / dest, job) != hash)
                            throw std::runtime_error("catalog source changed during archive");
                        byHash.emplace(hash, dest);
                    }
                    row["path"] = byHash.at(hash).generic_u8string();
                    if (row.at("kind") == "video")
                        videos[original] = row.at("path");
                }
                for (auto &row : catalog.at("files"))
                    if (row.contains("video"))
                        row["video"] = videos.at(row.at("video").get<string>());
                data["catalog"] = std::move(catalog);
            }
        }
        auto checksum = digest(data.dump());
        J v2 = {{"schema_version", 2},
                {"mono", data},
                {"mono_sha256", checksum},
                {"source_sha256", digest(raw)},
                {"devices", J::array()},
                {"clocks", J::array()},
                {"targets", J::array({data.at("board")})},
                {"layout", J::object()},
                {"current", {{"mono", data.at("id")}}}};
        fs::create_directory(temp / "backup");
        if (bundle) {
            copyIndex(base, temp, envelope.at("mono_sha256"), checksum);
            v2 = std::move(envelope);
            v2["mono"] = data;
            v2["mono_sha256"] = checksum;
        } else
            createIndex(temp, data);
        writeFile(temp / "backup/project.v1.json", raw);
        writeFile(temp / "project.json", v2.dump());
        if (bundle)
            copyPublished(base, temp);
        if (bytes(temp / "backup/project.v1.json") != raw || readMono(temp / "project.json") != data)
            throw std::runtime_error("migration readback failed");
        J v2Receipt = {{"schema_version", 2},
                       {"project", (out / "project.json").generic_u8string()},
                       {"source_sha256", digest(raw)},
                       {"mono_sha256", checksum}};
        if (fs::exists(out))
            throw std::runtime_error("destination exists");
        publishDirectory(temp, out, job);
        return v2Receipt;
    } catch (...) {
        std::error_code ec;
        fs::remove_all(temp, ec);
        throw;
    }
}
} // namespace studio
