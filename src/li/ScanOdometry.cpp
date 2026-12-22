#include "ScanOdometry.hpp"
#include <unordered_map>
namespace studio::li {
namespace {
struct Cell {
    int x, y, z;
    bool operator==(const Cell &b) const { return x == b.x && y == b.y && z == b.z; }
};
struct Hash {
    size_t operator()(Cell c) const {
        return size_t(c.x) * 73856093u ^ size_t(c.y) * 19349663u ^ size_t(c.z) * 83492791u;
    }
};
Cell key(V p, double scale) {
    return {int(floor(p[0] / scale)), int(floor(p[1] / scale)), int(floor(p[2] / scale))};
}
struct Patch {
    int count = 0;
    V center{}, normal{};
    R scatter = R::zeros();
    void push(V p) {
        center += p;
        scatter += p * p.t();
        count++;
    }
    bool finish() {
        if (count < 5)
            return false;
        center /= double(count);
        scatter = scatter / double(count) - center * center.t();
        V lambda;
        R basis;
        cv::eigen(scatter, lambda, basis);
        if (lambda[1] < 1e-5 || lambda[2] > .12 * lambda[1] || lambda[1] < .025 * lambda[0])
            return false;
        normal = V(basis(2, 0), basis(2, 1), basis(2, 2));
        return true;
    }
};
struct Grid {
    std::unordered_map<Cell, Patch, Hash> cells;
    double step;
    explicit Grid(const Scan &s, double h) : step(h) {
        for (auto &p : s.points)
            cells[key(p.xyz, h)].push(p.xyz);
        for (auto it = cells.begin(); it != cells.end();) {
            if (!it->second.finish())
                it = cells.erase(it);
            else
                ++it;
        }
    }
    const Patch *find(V x) const {
        auto c = key(x, step);
        double best = step * step * 1.44;
        const Patch *match = nullptr;
        for (int i = -1; i <= 1; i++)
            for (int j = -1; j <= 1; j++)
                for (int k = -1; k <= 1; k++) {
                    auto it = cells.find({c.x + i, c.y + j, c.z + k});
                    if (it == cells.end())
                        continue;
                    auto &patch = it->second;
                    V d = x - patch.center;
                    double cost = d.dot(d) + 2 * pow(d.dot(patch.normal), 2);
                    if (cost < best) {
                        best = cost;
                        match = &patch;
                    }
                }
        return match;
    }
};
} // namespace
vector<CloudPoint> thin(const vector<CloudPoint> &points, double step) {
    rig::require(step >= .001 && step < 100, "invalid voxel step");
    vector<CloudPoint> out;
    std::unordered_map<Cell, int, Hash> index;
    for (auto &p : points) {
        auto d = norm(p.xyz);
        if (!(d > .15 && d < 1000))
            continue;
        auto c = key(p.xyz, step);
        auto slot = index.emplace(c, int(out.size()));
        if (slot.second)
            out.push_back(p);
        else {
            auto &prev = out[slot.first->second];
            V mid = step * V(c.x + .5, c.y + .5, c.z + .5);
            if (norm(p.xyz - mid) < norm(prev.xyz - mid))
                prev = p;
        }
    }
    return out;
}
Registration registerScans(const Scan &target, const Scan &source, Pose pose, Job &job) {
    Registration r;
    r.data = {{"from", source.id},
              {"to", target.id},
              {"levels", J::array()},
              {"usable", false},
              {"T_previous_current", nullptr}};
    auto fail = [&](string why) {
        r.data["reason"] = why;
        return r;
    };
    using M = cv::Matx<double, 6, 6>;
    using Twist = cv::Vec<double, 6>;
    for (double cell : {1.2, .8, .5}) {
        Grid map(target, cell);
        auto pts = thin(source.points, cell * .25);
        J level = {{"cell_m", cell}, {"patches", map.cells.size()}, {"samples", pts.size()}};
        if (map.cells.size() < 6 || pts.size() < 40)
            return fail("insufficient_surfaces");
        bool converged = false;
        for (int iter = 0; iter < 16; iter++) {
            job.check();
            auto rot = pose.rot();
            auto t = pose.t();
            R directions = R::zeros();
            M h = M::zeros();
            Twist rhs{};
            int used = 0;
            double ss = 0;
            for (auto &p : pts) {
                V x = rot * p.xyz + t;
                auto patch = map.find(x);
                if (!patch)
                    continue;
                auto n = patch->normal;
                double e = n.dot(x - patch->center);
                if (abs(e) > cell * .42)
                    continue;
                double w = std::min(1., cell * .09 / std::max(1e-9, abs(e)));
                auto a = x.cross(n);
                Twist j(a[0], a[1], a[2], n[0], n[1], n[2]);
                h += w * (j * j.t());
                rhs -= w * e * j;
                directions += w * (n * n.t());
                ss += e * e;
                used++;
            }
            V eig;
            cv::eigen(directions, eig);
            double ratio = eig[2] / std::max(1., eig[0]);
            double fraction = double(used) / pts.size();
            level.update(J{{"iterations", iter + 1},
                           {"inliers", used},
                           {"overlap", fraction},
                           {"normal_ratio", ratio},
                           {"rms_m", used ? J(sqrt(ss / used)) : J(nullptr)}});
            if (used < 35 || fraction < .10 || ratio < .008) {
                r.data["levels"].push_back(level);
                return fail(used < 35 || fraction < .10 ? "low_overlap" : "weak_normals");
            }
            M scale = M::eye();
            for (int i = 0; i < 6; i++)
                scale(i, i) = 1. / sqrt(std::max(h(i, i), 1.e-10));
            Twist singular;
            cv::eigen(scale * h * scale, singular);
            double condition = singular[0] / std::max(1.e-14, singular[5]);
            level["condition"] = condition;
            Twist delta;
            if (condition > 5e4 || !cv::solve(h, rhs, delta, cv::DECOMP_CHOLESKY)) {
                r.data["levels"].push_back(level);
                return fail("weak_geometry");
            }
            V omega(delta[0], delta[1], delta[2]), dt(delta[3], delta[4], delta[5]);
            if (norm(omega) > .4 || norm(dt) > 1.5)
                return fail("registration_diverged");
            pose = rig::compose(Pose(omega, dt), pose);
            if (norm(omega) < .00015 && norm(dt) < .0006) {
                converged = true;
                break;
            }
        }
        level["converged"] = converged;
        r.data["levels"].push_back(level);
        if (cell < .6 && (!converged && level.at("rms_m") > .065))
            return fail("registration_unstable");
    }
    r.ok = true;
    r.pose = pose;
    r.data["usable"] = true;
    r.data["T_previous_current"] = rig::matrix(pose);
    return r;
}
} // namespace studio::li
