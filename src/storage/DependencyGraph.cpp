#include "DependencyGraph.hpp"
#include "ProjectStore.hpp"
#include "streams/ImageSource.hpp"
#include "core/CalibrationService.hpp"
#include <sqlite3.h>
#include <memory>

namespace studio {
using namespace mono;
namespace {
using Connection = std::unique_ptr<sqlite3, decltype(&sqlite3_close)>;
using Statement = std::unique_ptr<sqlite3_stmt, decltype(&sqlite3_finalize)>;
class Index {
    Connection db{nullptr, sqlite3_close};
    void check(int rc) {
        if (rc != SQLITE_OK)
            throw std::runtime_error(db ? sqlite3_errmsg(db.get()) : "cannot open project index");
    }

  public:
    Index(fs::path file, bool create, bool writable = false) {
        sqlite3 *ptr = nullptr;
        int rc = sqlite3_open_v2(file.u8string().c_str(), &ptr,
                                 create ? SQLITE_OPEN_READWRITE | SQLITE_OPEN_CREATE
                                        : (writable ? SQLITE_OPEN_READWRITE : SQLITE_OPEN_READONLY),
                                 nullptr);
        db.reset(ptr);
        check(rc);
        exec("PRAGMA foreign_keys=ON; PRAGMA trusted_schema=OFF;");
    }
    void backupFrom(Index &source) {
        auto copy = sqlite3_backup_init(db.get(), "main", source.db.get(), "main");
        if (!copy)
            throw std::runtime_error(sqlite3_errmsg(db.get()));
        int rc = sqlite3_backup_step(copy, -1);
        check(sqlite3_backup_finish(copy));
        if (rc != SQLITE_DONE)
            throw std::runtime_error("incomplete SQLite snapshot");
    }
    void exec(const char *sql) { check(sqlite3_exec(db.get(), sql, nullptr, nullptr, nullptr)); }
    // Only the first column is consumed by diagnostic queries.
    vector<string> query(const char *sql, const vector<J> &params = {}) {
        sqlite3_stmt *raw = nullptr;
        int rc = sqlite3_prepare_v2(db.get(), sql, -1, &raw, nullptr);
        Statement stmt(raw, sqlite3_finalize);
        check(rc);
        int i = 0;
        for (auto &p : params) {
            ++i;
            if (p.is_number_integer())
                check(sqlite3_bind_int64(raw, i, p.get<int64_t>()));
            else if (p.is_number_float())
                check(sqlite3_bind_double(raw, i, p.get<double>()));
            else {
                auto &value = p.get_ref<const string &>();
                check(sqlite3_bind_text(raw, i, value.data(), int(value.size()), SQLITE_TRANSIENT));
            }
        }
        vector<string> result;
        while ((rc = sqlite3_step(raw)) == SQLITE_ROW) {
            auto text = sqlite3_column_text(raw, 0);
            if (!text)
                throw std::runtime_error("invalid null in project index");
            result.emplace_back(reinterpret_cast<const char *>(text), sqlite3_column_bytes(raw, 0));
        }
        if (rc != SQLITE_DONE)
            check(rc);
        return result;
    }
};
} // namespace

static void matchSnapshot(Index &db, const string &hash) {
    if (db.query("SELECT value FROM event WHERE kind='snapshot'") != vector<string>{hash})
        throw std::runtime_error("project and index do not match");
}

std::map<string, string> published(const fs::path &dir, const string &snapshotHash) {
    Index db(dir / "index.sqlite", false);
    matchSnapshot(db, snapshotHash);
    std::map<string, string> result;
    for (auto &s : db.query("SELECT value FROM event WHERE kind='published'")) {
        auto pair = J::parse(s);
        string id = pair.at("run_id");
        if (!result.emplace(id, pair.at("sha256").get<string>()).second ||
            db.query("SELECT id FROM run WHERE id=?", {id}).empty())
            throw std::runtime_error("inconsistent run registry");
    }
    return result;
}

bool indexRun(const fs::path &dir, const string &snapshotHash, const string &id, const string &hash,
              const string &state) {
    Index db(dir / "index.sqlite", false, true);
    db.exec("PRAGMA synchronous=FULL; BEGIN IMMEDIATE");
    matchSnapshot(db, snapshotHash);
    string receipt = J{{"run_id", id}, {"sha256", hash}}.dump();
    if (!db.query("SELECT id FROM run WHERE id=?", {id}).empty()) {
        if (db.query("SELECT value FROM event WHERE kind='published' AND value=?", {receipt}).empty())
            throw std::runtime_error("run ID collision");
        db.exec("COMMIT");
        return false;
    }
    db.query("INSERT INTO run VALUES(?,?)", {id, state});
    db.query("INSERT INTO artifact VALUES(?,'mono-run',?)", {"run:" + id, id});
    db.query("INSERT INTO dependency VALUES('mono-input',?)", {"run:" + id});
    db.query("INSERT INTO event(kind,value) VALUES('published',?)", {receipt});
    db.exec("COMMIT");
    return true;
}

void copyIndex(const fs::path &from, const fs::path &to, const string &before, const string &after) {
    Index source(from / "index.sqlite", false), target(to / "index.sqlite", true);
    target.backupFrom(source);
    if (target.query("PRAGMA quick_check") != vector<string>{"ok"} ||
        !target.query("PRAGMA foreign_key_check").empty() ||
        target.query("SELECT value FROM event WHERE kind='snapshot'") != vector<string>{before})
        throw std::runtime_error("inconsistent archive index");
    target.exec("BEGIN IMMEDIATE");
    target.query("UPDATE event SET value=? WHERE kind='snapshot'", {after});
    target.query("INSERT INTO event(kind,value) VALUES('archive',?)", {before});
    target.exec("COMMIT");
}

void createIndex(const fs::path &dir, const J &snapshot) {
    Index db(dir / "index.sqlite", true);
    db.exec(R"SQL(
PRAGMA synchronous=FULL;
BEGIN IMMEDIATE;
PRAGMA user_version=2;
CREATE TABLE sensor(id TEXT PRIMARY KEY,kind TEXT NOT NULL);
CREATE TABLE session(id TEXT PRIMARY KEY);
CREATE TABLE stream(id TEXT PRIMARY KEY,sensor_id TEXT REFERENCES sensor,session_id TEXT REFERENCES session);
CREATE TABLE sync_group(id TEXT PRIMARY KEY);
CREATE TABLE sample(id TEXT PRIMARY KEY,stream_id TEXT REFERENCES stream,stamp_ns INTEGER,sequence INTEGER,
 path TEXT NOT NULL,raw_hash TEXT NOT NULL,group_id TEXT REFERENCES sync_group,split TEXT NOT NULL);
CREATE INDEX timeline ON sample(stream_id,stamp_ns,sequence);
CREATE TABLE observation(frame_id TEXT REFERENCES sample,target_id TEXT,point_id INTEGER,u REAL,v REAL,
 PRIMARY KEY(frame_id,target_id,point_id));
CREATE TABLE exclusion(frame_id TEXT REFERENCES sample,point_id INTEGER,reason TEXT);
CREATE TABLE run(id TEXT PRIMARY KEY,state TEXT NOT NULL);
CREATE TABLE artifact(id TEXT PRIMARY KEY,kind TEXT NOT NULL,run_id TEXT REFERENCES run);
CREATE TABLE dependency(parent_artifact TEXT REFERENCES artifact,child_artifact TEXT REFERENCES artifact,
 PRIMARY KEY(parent_artifact,child_artifact));
CREATE TABLE event(id INTEGER PRIMARY KEY,kind TEXT NOT NULL,value TEXT NOT NULL);
INSERT INTO sensor VALUES('cam0','camera');
INSERT INTO session VALUES('legacy');
INSERT INTO stream VALUES('image','cam0','legacy');
INSERT INTO artifact VALUES('mono-input','snapshot',NULL);
)SQL");
    db.query("INSERT INTO event(kind,value) VALUES('snapshot',?)", {digest(snapshot.dump())});
    int sequence = 0;
    for (auto &f : snapshot.at("frames")) {
        auto id = f.at(0).get<string>();
        db.query("INSERT OR IGNORE INTO sync_group VALUES(?)", {f.at(3)});
        db.query("INSERT INTO sample VALUES(?,'image',NULL,?,?,?,?,?)",
                 {id, sequence++, f.at(1), f.at(2), f.at(3), f.at(4)});
        db.query("INSERT INTO artifact VALUES(?,'image',NULL)", {"frame:" + id});
        db.query("INSERT INTO dependency VALUES(?,'mono-input')", {"frame:" + id});
        int point = 0;
        for (auto &uv : f.at(19))
            db.query("INSERT INTO observation VALUES(?,'board',?,?,?)", {id, point++, uv.at(0), uv.at(1)});
        for (auto &k : f.at(18))
            db.query("INSERT INTO exclusion VALUES(?,?,'excluded')", {id, k});
        if (!f.at(7).get<bool>() || f.at(5) != "")
            db.query("INSERT INTO exclusion VALUES(?,NULL,?)", {id, f.at(5) == "" ? J("disabled") : f.at(5)});
    }
    for (auto &[model, run] : snapshot.at("runs").items()) {
        string id = snapshot.at("id").get<string>() + "-" + model;
        db.query("INSERT INTO run VALUES(?,?)",
                 {id, run.at("doc").contains("parameters") ? "evaluated" : "failed"});
        db.query("INSERT INTO artifact VALUES(?,'model',?)", {"result:" + id, id});
        db.query("INSERT INTO dependency VALUES('mono-input',?)", {"result:" + id});
    }
    db.exec("COMMIT");
}

J inspect(const fs::path &project) {
    auto data = readMono(project);
    auto dir = fs::absolute(project).parent_path();
    Index db(dir / "index.sqlite", false);
    if (db.query("PRAGMA quick_check") != vector<string>{"ok"} ||
        !db.query("PRAGMA foreign_key_check").empty() ||
        db.query("SELECT value FROM event WHERE kind='snapshot'") != vector<string>{digest(data.dump())})
        throw std::runtime_error("invalid or mismatched project index");
    J issues = J::array();
    std::set<string> affected;
    size_t checked = 0;
    auto checkSources = [&](const J &snapshot, const string &label) {
        auto root = dir / fs::u8path(snapshot.at("root").get<string>());
        for (auto &f : snapshot.at("frames")) {
            ++checked;
            auto id = f.at(0).get<string>();
            auto path = root / fs::u8path(f.at(1).get<string>());
            bool exists = fs::is_regular_file(path);
            if (exists && digest(bytes(path)) == f.at(2))
                continue;
            issues.push_back({{"snapshot", label},
                              {"frame_id", id},
                              {"path", f.at(1)},
                              {"reason", exists ? "changed" : "missing"}});
            if (label == "current")
                affected.insert("mono-input");
        }
    };
    checkSources(data, "current");
    if (data.contains("catalog")) {
        Job job;
        for (auto &row : data.at("catalog").at("files")) {
            if (row.at("problem") != "")
                continue;
            ++checked;
            auto file = dir / fs::u8path(row.at("path").get<string>());
            bool exists = fs::is_regular_file(file);
            if (exists && hashFile(file, job) == row.at("hash"))
                continue;
            issues.push_back({{"snapshot", "catalog"},
                              {"path", row.at("path")},
                              {"reason", exists ? "changed" : "missing"}});
        }
    }
    if (data.contains("A"))
        checkSources(data.at("A"), "A");
    if (data.contains("history")) {
        int i = 0;
        for (auto &item : data.at("history"))
            checkSources(item, "history/" + std::to_string(i++));
    }
    bool stale = false;
    if (!data.at("runs").empty()) {
        Request input;
        RunSet result;
        stale = !restore(data, input, result, dir);
        if (stale)
            affected.insert("mono-input");
    }
    if (!affected.empty()) {
        auto children = db.query(R"SQL(
WITH RECURSIVE impacted(id) AS (
 SELECT child_artifact FROM dependency WHERE parent_artifact=?
 UNION
 SELECT child_artifact FROM dependency JOIN impacted ON parent_artifact=impacted.id
) SELECT id FROM impacted
)SQL",
                                 {"mono-input"});
        affected.insert(children.begin(), children.end());
    }
    return {
        {"schema_version", 2},           {"sources_ok", issues.empty()}, {"frames", data.at("frames").size()},
        {"checked_references", checked}, {"snapshot_stale", stale},      {"issues", issues},
        {"stale_artifacts", affected}};
}
} // namespace studio
