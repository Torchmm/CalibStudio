#include "GroupBuilder.hpp"
#include "time/ClockMap.hpp"
#include <algorithm>
#include <cmath>
#include <limits>
#include <tuple>

namespace studio {
using namespace mono;
namespace {
using Indices = vector<size_t>;
void require(bool ok, const string &why) {
    if (!ok)
        throw std::invalid_argument(why);
}
string textKey(const J &row, const string &key) {
    auto value = row.at(key).get<string>();
    require(value.find_first_not_of(" \t\n\r") != string::npos, "empty " + key);
    return value;
}
struct Score {
    int count = 0;
    Ns cost = 0;
    bool better(const Score &b) const { return count > b.count || (count == b.count && cost < b.cost); }
    Score extend(Ns span) const { return {count + 1, addNs(cost, span)}; }
};
struct Candidate {
    Indices rows;
    Ns span;
    Score head, tail;
};
struct Matcher {
    const J &frames;
    vector<string> sensors;
    string rule;
    Job &job;
    Ns window = 0;
    vector<std::optional<Ns>> stamp;
    vector<string> reason;
    J result = {{"groups", J::array()}, {"unmatched", J::array()}, {"ambiguous", J::array()}};

    J member(size_t i) const {
        const auto &r = frames.at(i);
        return {{"sensor_id", r.at("sensor_id")}, {"frame_id", r.at("frame_id")}, {"index", i}};
    }
    void emitGroup(const Indices &rows, const string &key) {
        auto &first = frames.at(rows.front());
        std::set<string> missing(sensors.begin(), sensors.end());
        J members = J::array(), identity = J::array();
        Ns low = INT64_MAX, high = INT64_MIN;
        bool timed = true;
        for (auto i : rows) {
            auto &r = frames.at(i);
            require(r.at("split") == first.at("split"), "group crosses split boundary");
            require(missing.erase(r.at("sensor_id").get<string>()) == 1 && reason[i] != "used",
                    "frame reused");
            reason[i] = "used";
            identity.push_back({r.at("sensor_id"), r.at("frame_id")});
            auto item = member(i);
            item["delta_ns"] = nullptr;
            if (stamp[i]) {
                low = std::min(low, *stamp[i]);
                high = std::max(high, *stamp[i]);
                if (stamp[rows.front()])
                    item["delta_ns"] = std::to_string(subtractNs(*stamp[i], *stamp[rows.front()]));
            } else
                timed = false;
            members.push_back(item);
        }
        J scope = {first.at("session"), first.at("segment"), rule, key, identity};
        result["groups"].push_back(
            {{"group_id", digest(scope.dump())},
             {"session", first.at("session")},
             {"segment", first.at("segment")},
             {"split", first.at("split")},
             {"key", key},
             {"members", members},
             {"missing", missing},
             {"span_ns", timed ? J(std::to_string(subtractNs(high, low))) : J(nullptr)},
             {"evidence", rule},
             {"confidence", rule == "time"           ? "bounded_motion"
                            : rule == "dataset_pair" ? "dataset_only"
                                                     : "declared_id"}});
    }
    void exact(const Indices &rows, const string &key, bool elsewhere) {
        std::map<string, Indices> bySensor;
        for (auto i : rows)
            bySensor[frames.at(i).at("sensor_id")].push_back(i);
        Indices unique;
        for (auto &s : sensors) {
            auto &entries = bySensor[s];
            if (entries.size() == 1)
                unique.push_back(entries.front());
            else
                for (auto i : entries)
                    reason[i] = "duplicate_key";
        }
        if (unique.size() >= 2)
            emitGroup(unique, key);
        else
            for (auto i : unique)
                reason[i] = elsewhere ? "different_segment" : "missing_peer";
    }
    // Each candidate is one whole tuple. Strict order in every stream forbids frame reuse.
    // Forward + backward optimal scores identify every globally tied tuple at each rank.
    void timedBlock(const Indices &block) {
        std::map<string, Indices> lanes;
        for (auto i : block) {
            lanes[frames.at(i).at("sensor_id")].push_back(i);
            reason[i] = "outside_window";
        }
        if (lanes.size() != sensors.size())
            return;
        vector<Candidate> candidates;
        Indices path;
        auto enumerate = [&](auto &self, Ns low, Ns high) -> void {
            if (path.size() == sensors.size()) {
                require(candidates.size() < 4096,
                        "dense time window: narrow tolerance or segment the acquisition");
                candidates.push_back({path, subtractNs(high, low)});
                return;
            }
            auto &lane = lanes.at(sensors[path.size()]);
            auto begin = std::lower_bound(lane.begin(), lane.end(), low, [&](size_t i, Ns bound) {
                return *stamp[i] < bound && uint64_t(bound) - uint64_t(*stamp[i]) > uint64_t(window);
            });
            for (auto it = begin; it != lane.end(); ++it) {
                Ns t = *stamp[*it];
                auto a = std::min(t, low), b = std::max(t, high);
                if (uint64_t(b) - uint64_t(a) > uint64_t(window)) {
                    if (t > high)
                        break;
                    continue;
                }
                path.push_back(*it);
                self(self, a, b);
                path.pop_back();
            }
        };
        for (auto i : lanes.at(sensors.front())) {
            job.check();
            path = {i};
            enumerate(enumerate, *stamp[i], *stamp[i]);
        }
        auto before = [&](const Candidate &a, const Candidate &b) {
            for (size_t k = 0; k < sensors.size(); ++k)
                if (*stamp[a.rows[k]] >= *stamp[b.rows[k]])
                    return false;
            return true;
        };
        Score optimum;
        for (size_t i = 0; i < candidates.size(); i++) {
            job.check();
            auto &c = candidates[i];
            Score best;
            for (size_t j = 0; j < i; j++)
                if (candidates[j].head.better(best) && before(candidates[j], c))
                    best = candidates[j].head;
            c.head = best.extend(c.span);
            if (c.head.better(optimum))
                optimum = c.head;
            for (auto row : c.rows)
                reason[row] = "competing_candidate";
        }
        vector<vector<size_t>> choices(optimum.count);
        for (size_t i = candidates.size(); i-- > 0;) {
            job.check();
            auto &c = candidates[i];
            Score best;
            for (size_t j = i + 1; j < candidates.size(); j++)
                if (candidates[j].tail.better(best) && before(c, candidates[j]))
                    best = candidates[j].tail;
            c.tail = best.extend(c.span);
            if (c.head.count + best.count == optimum.count && addNs(c.head.cost, best.cost) == optimum.cost)
                choices[c.head.count - 1].push_back(i);
        }
        for (auto &rank : choices) {
            if (rank.size() == 1) {
                emitGroup(candidates[rank[0]].rows, "");
                continue;
            }
            J alternatives = J::array();
            for (auto i : rank) {
                J tuple = J::array();
                for (auto row : candidates[i].rows) {
                    reason[row] = "tied_candidate";
                    tuple.push_back(member(row));
                }
                alternatives.push_back(tuple);
            }
            result["ambiguous"].push_back(alternatives);
        }
    }
    void timed(Indices rows) {
        std::stable_sort(rows.begin(), rows.end(), [&](auto a, auto b) { return *stamp[a] < *stamp[b]; });
        Indices block;
        for (auto i : rows) {
            if (!block.empty() && uint64_t(*stamp[i]) - uint64_t(*stamp[block.back()]) > uint64_t(window)) {
                timedBlock(block);
                block.clear();
            }
            block.push_back(i);
        }
        if (!block.empty())
            timedBlock(block);
    }
};
} // namespace

J buildGroups(const J &cfg, Job &job) {
    require(cfg.at("schema_version") == 2, "expected schema_version 2");
    auto sensors = cfg.at("sensors").get<vector<string>>();
    auto &frames = cfg.at("frames");
    auto rule = textKey(cfg, "association");
    require(frames.is_array() && !frames.empty(), "empty frame list");
    std::set<string> cameras(sensors.begin(), sensors.end());
    require(cameras.size() >= 2 && cameras.size() == sensors.size() && !cameras.count(""),
            "expected distinct camera ids");
    bool timed = rule == "time";
    require(timed || rule == "trigger" || rule == "stationary" || rule == "dataset_pair",
            "unsupported association");
    Matcher m{frames, sensors, rule, job};
    m.stamp.resize(frames.size());
    m.reason.resize(frames.size());
    m.result["association"] = rule;
    if (timed) {
        m.result["clock_ref"] = textKey(cfg, "clock_ref");
        double speed = cfg.at("max_motion_px_s"), shift = cfg.at("allowed_shift_px");
        double ns = 1e9 * shift / speed;
        require(speed > 0 && shift > 0 && std::isfinite(speed) && ns >= 1 && ns < double(INT64_MAX),
                "invalid motion budget");
        m.window = Ns(std::floor(ns));
        m.result["window_ns"] = std::to_string(m.window);
    }
    if (rule == "dataset_pair")
        m.result["pair_source"] = textKey(cfg, "pair_source");
    string field = rule == "trigger" ? "trigger_id" : rule == "stationary" ? "pose_id" : "pair_id";
    using Scope = std::tuple<string, string, string>;
    std::map<Scope, Indices> partitions;
    std::map<string, std::multimap<Ns, size_t>> byTime;
    std::map<std::pair<string, string>, std::set<string>> segments;
    std::set<std::pair<string, string>> ids;
    for (size_t i = 0; i < frames.size(); ++i) {
        job.check();
        auto &r = frames.at(i);
        auto s = textKey(r, "sensor_id"), id = textKey(r, "frame_id"), session = textKey(r, "session"),
             segment = textKey(r, "segment");
        require(cameras.count(s), "unknown camera " + s);
        require(ids.emplace(s, id).second, "repeated frame " + s + "/" + id);
        auto split = textKey(r, "split");
        require(split == "fit" || split == "select" || split == "holdout" || split == "inspection",
                "invalid frame split");
        if (r.contains("reference_ns") && r.at("reference_ns").is_string() &&
            r.value("time_source", "") == "corrected")
            m.stamp[i] = parseTime(r.at("reference_ns"));
        string key;
        if (timed) {
            if (!m.stamp[i]) {
                m.reason[i] = "unknown_time";
                continue;
            }
            byTime[session].emplace(*m.stamp[i], i);
        } else {
            if (!r.contains(field) || r.at(field).is_null()) {
                m.reason[i] = "missing_" + field;
                continue;
            }
            if (rule == "stationary" && !r.value("stationary", false)) {
                m.reason[i] = "stationarity_unconfirmed";
                continue;
            }
            key = textKey(r, field);
            segments[{session, key}].insert(segment);
        }
        partitions[{session, segment, key}].push_back(i);
    }
    for (auto &[scope, rows] : partitions) {
        job.check();
        auto &[session, segment, key] = scope;
        if (timed)
            m.timed(rows);
        else
            m.exact(rows, key, segments.at({session, key}).size() > 1);
    }
    for (size_t i = 0; i < frames.size(); i++) {
        if (m.reason[i] == "used")
            continue;
        if (timed && m.reason[i] == "outside_window") {
            job.check();
            auto &r = frames.at(i);
            auto &peers = byTime.at(r.at("session").get<string>());
            Ns t = *m.stamp[i];
            auto low = t < INT64_MIN + m.window ? INT64_MIN : t - m.window;
            auto high = t > INT64_MAX - m.window ? INT64_MAX : t + m.window;
            for (auto it = peers.lower_bound(low); it != peers.end() && it->first <= high; ++it) {
                auto &other = frames.at(it->second);
                if (other.at("sensor_id") != r.at("sensor_id") && other.at("segment") != r.at("segment")) {
                    m.reason[i] = "different_segment";
                    break;
                }
            }
        }
        auto item = m.member(i);
        item["reason"] = m.reason[i];
        item["session"] = frames[i]["session"];
        item["segment"] = frames[i]["segment"];
        m.result["unmatched"].push_back(item);
    }
    return m.result;
}
} // namespace studio
