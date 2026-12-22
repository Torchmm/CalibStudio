#include "RigInitializer.hpp"
#include <queue>
#include <numeric>
namespace studio::rig {
J initialize(const Dataset &data, const string &reference, const Options &options, Job &job) {
    require(data.cameras.count(reference), "unknown reference");
    auto links = edges(data, options, job);
    vector<size_t> order;
    for (size_t i = 0; i < links.size(); ++i)
        if (links[i]["valid"] == true && links[i]["ignored"] == false)
            order.push_back(i);
    std::stable_sort(order.begin(), order.end(),
                     [&](size_t a, size_t b) { return links[a]["weight"] > links[b]["weight"]; });
    std::map<string, string> parent;
    std::map<string, vector<size_t>> tree;
    for (auto &[id, k] : data.cameras)
        parent[id] = id;
    auto find = [&](string id) {
        while (id != parent.at(id)) {
            parent[id] = parent.at(parent.at(id));
            id = parent.at(id);
        }
        return id;
    };
    size_t components = parent.size();
    for (auto i : order) {
        job.check();
        auto &edge = links[i];
        string a = edge.at("from"), b = edge.at("to");
        auto x = find(a), y = find(b);
        if (x == y)
            continue;
        parent[x] = y;
        --components;
        edge["tree"] = true;
        edge["bridge"] = true;
        tree[a].push_back(i);
        tree[b].push_back(i);
    }
    // Orient the maximum spanning forest. Each stored pose maps camera coordinates to its local root.
    std::map<string, Pose> poses;
    std::map<string, vector<size_t>> paths;
    J nodes = J::object();
    vector<string> roots = {reference};
    for (auto &[id, k] : data.cameras)
        if (id != reference)
            roots.push_back(id);
    size_t reachable = 0;
    for (auto &root : roots) {
        if (poses.count(root))
            continue;
        std::queue<string> todo;
        todo.push(root);
        poses[root] = Pose{};
        nodes[root]["path"] = J::array({root});
        while (!todo.empty()) {
            auto u = todo.front();
            todo.pop();
            job.check();
            auto &node = nodes[u];
            node["component_root"] = root;
            node["matrix"] = root == reference ? matrix(poses.at(u)) : J(nullptr);
            if (root == reference)
                ++reachable;
            for (auto index : tree[u]) {
                auto &e = links[index];
                bool forward = e.at("from") == u;
                string v = e.at(forward ? "to" : "from");
                if (poses.count(v))
                    continue;
                auto edge = decode(e.at("matrix"));
                poses[v] = compose(poses.at(u), forward ? inverse(edge) : edge);
                paths[v] = paths[u];
                paths[v].push_back(index);
                nodes[v]["path"] = node.at("path");
                nodes[v]["path"].push_back(v);
                todo.push(v);
            }
        }
    }
    // Each non-tree edge defines one fundamental cycle. Its tree path cannot contain a bridge.
    for (auto i : order) {
        auto &e = links[i];
        if (e["tree"] == true)
            continue;
        string a = e.at("from"), b = e.at("to");
        auto &p = paths[a], &q = paths[b];
        size_t shared = 0;
        while (shared < p.size() && shared < q.size() && p[shared] == q[shared])
            ++shared;
        for (auto path : {&p, &q})
            for (size_t j = shared; j < path->size(); j++)
                links[(*path)[j]]["bridge"] = false;
        auto direct = decode(e.at("matrix"));
        auto derived = compose(inverse(poses.at(b)), poses.at(a));
        e["tree_difference_rad"] = norm(logRotation(direct.rot() * derived.rot().t()));
        e["tree_difference_m"] = norm(direct.t() - derived.t());
    }
    size_t bridges = 0;
    for (auto &edge : links)
        if (edge.at("bridge") == true)
            ++bridges;
    return {{"schema_version", 2},
            {"task", "rig_graph"},
            {"reference", reference},
            {"unit", "m"},
            {"nodes", nodes},
            {"edges", links},
            {"components", components},
            {"reachable", reachable},
            {"bridges", bridges},
            {"cycles", order.size() + components - parent.size()},
            {"active_edges", order.size()},
            {"fit_groups", data.fit.size()},
            {"held_groups", data.held.size()},
            {"excluded", data.excluded},
            {"removed_points", data.removed}};
}
} // namespace studio::rig
namespace studio {
mono::J initializeRig(const mono::J &snapshot, const mono::string &reference, bool review,
                      const rig::Options &options, mono::Job &job) {
    auto graph = rig::initialize(rig::collect(snapshot, review, options, job), reference, options, job);
    graph["mode"] = review ? "dataset_review" : "initialization";
    graph["rig_digest"] = mono::digest(snapshot.dump());
    return graph;
}
} // namespace studio
