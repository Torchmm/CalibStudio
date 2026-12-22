#include "Deskewer.hpp"
namespace studio::li {
namespace {
SurfelMap::Key key(V p, double s) {
    rig::require(norm(p) < 1.e5, "invalid world point");
    return {int(floor(p[0] / s)), int(floor(p[1] / s)), int(floor(p[2] / s))};
}
} // namespace
SurfelMap::SurfelMap(vector<double> cells) {
    std::sort(cells.begin(), cells.end());
    for (double size : cells) {
        rig::require(size >= .02 && size <= 10, "invalid surface cell size");
        levels.push_back({size, {}});
    }
}
void SurfelMap::insert(int scan, V p) {
    for (auto &level : levels) {
        auto &v = level.patches[key(p, level.cell)];
        v.cell = level.cell;
        v.count++;
        v.center += p;
        v.moment += p * p.t();
        v.sources.insert(scan);
    }
}
void SurfelMap::finish() {
    for (auto &level : levels) {
        for (auto it = level.patches.begin(); it != level.patches.end();) {
            auto &v = it->second;
            v.center /= double(v.count);
            R cov = v.moment / double(v.count) - v.center * v.center.t();
            V eig;
            R vectors;
            cv::eigen(cov, eig, vectors);
            v.sigma = sqrt(std::max(0., eig[2]));
            if (v.sources.size() < 2 || v.count < 9 || eig[1] < .00012 || eig[1] < .04 * eig[0] ||
                eig[2] > .09 * eig[1] || v.sigma > .04) {
                it = level.patches.erase(it);
                continue;
            }
            v.normal = {vectors(2, 0), vectors(2, 1), vectors(2, 2)};
            ++it;
        }
    }
}
const Surfel *SurfelMap::match(int scan, V p, V o) const {
    auto ray = p - o;
    double range = norm(ray);
    if (range < .3 || range > 90)
        return nullptr;
    for (auto &level : levels) {
        auto c = key(p, level.cell);
        const Surfel *best = nullptr;
        double cost = level.cell * level.cell;
        for (int x = -1; x <= 1; x++)
            for (int y = -1; y <= 1; y++)
                for (int z = -1; z <= 1; z++) {
                    auto it = level.patches.find({c[0] + x, c[1] + y, c[2] + z});
                    if (it == level.patches.end())
                        continue;
                    auto &v = it->second;
                    if (v.sources.count(scan) || std::abs(v.normal.dot(ray)) < .18 * range)
                        continue;
                    auto d = p - v.center;
                    double err = v.normal.dot(d);
                    if (std::abs(err) > std::min(.16, level.cell * .38))
                        continue;
                    double score = d.dot(d) + 5 * err * err + 4 * v.sigma * v.sigma;
                    if (score < cost) {
                        cost = score;
                        best = &v;
                    }
                }
        if (best)
            return best;
    }
    return nullptr;
}
vector<Link> associate(const Sweeps &scans, const std::set<int> &query, const std::set<int> &reference,
                       Job &job, int context) {
    vector<Link> bindings;
    for (int start = 0; start < int(scans.size()); start += 8) {
        job.check();
        SurfelMap map({.3, .65});
        for (int i = std::max(0, start - context); i < std::min(int(scans.size()), start + 8 + context); i++) {
            if (!reference.count(i))
                continue;
            for (auto &p : scans[i])
                map.insert(i, p.world);
        }
        map.finish();
        for (int i = start; i < std::min(start + 8, int(scans.size())); i++) {
            if (!query.count(i))
                continue;
            rig::require(!reference.count(i), "scan cannot score against itself");
            for (size_t j = 0; j < scans[i].size(); j++) {
                auto &p = scans[i][j];
                auto m = map.match(i, p.world, p.origin);
                if (!m)
                    continue;
                auto signedDistance = [&](V x) { return m->normal.dot(x - m->center); };
                bindings.push_back({i, j, m->normal, m->center, signedDistance(p.uncompensated),
                                    signedDistance(p.world), m->sigma, m->cell, m->sources});
            }
        }
    }
    return bindings;
}
J summarize(const vector<Link> &links) {
    J result = {{"count", links.size()},
                {"before_rms_m", nullptr},
                {"after_rms_m", nullptr},
                {"before_p95_m", nullptr},
                {"after_p95_m", nullptr}};
    if (links.empty())
        return result;
    for (bool after : {false, true}) {
        vector<double> errors;
        double ss = 0;
        for (auto &c : links) {
            double x = after ? c.after : c.before;
            ss += x * x;
            errors.push_back(std::abs(x));
        }
        result[after ? "after_rms_m" : "before_rms_m"] = sqrt(ss / links.size());
        result[after ? "after_p95_m" : "before_p95_m"] = rig::quantile(errors, .95);
    }
    return result;
}
} // namespace studio::li
