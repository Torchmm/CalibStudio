#include "LcSolver.hpp"
#include <numeric>
namespace studio::lc {
using rig::require;
V vec(const J &arr) {
    V p(arr.at(0), arr.at(1), arr.at(2));
    require(std::isfinite(norm(p)), "invalid coordinate");
    return p;
}
Pair pair(const J &g) {
    auto &l = g.at("lidar"), &c = g.at("camera"), &p = l.at("candidates").at(l.at("selected").get<size_t>());
    Pair r{g.at("id"),
           vec(c.at("normal")),
           vec(p.at("normal")),
           vec(c.at("center")),
           vec(p.at("center")),
           c.at("d"),
           p.at("d"),
           1.,
           false,
           &g};
    auto unit = [&](V &n, double &d) {
        double len = norm(n);
        require(len > 1.e-9 && std::isfinite(d), "invalid plane");
        if (d < 0) {
            len = -len;
            r.corrected = true;
        }
        n /= len;
        d /= len;
        require(d > 1.e-6, "plane crosses sensor");
    };
    unit(r.nC, r.dC);
    unit(r.nL, r.dL);
    r.weight = std::clamp(.01 / std::max(1.e-5, p.at("rms_m").get<double>()), .25, 2.);
    return r;
}
namespace {
bool fit(const vector<Pair> &obs, const vector<int> &ids, double h, Seed &seed) {
    R H = R::zeros();
    cv::Mat N(int(ids.size()), 3, CV_64F), y(N.rows, 1, CV_64F);
    for (int i = 0; i < N.rows; i++) {
        auto &r = obs[ids[i]];
        H += r.weight * r.nC * r.nL.t();
        for (int j = 0; j < 3; j++)
            N.at<double>(i, j) = sqrt(r.weight) * r.nC[j];
        y.at<double>(i) = sqrt(r.weight) * (r.dL - r.dC + h);
    }
    cv::Mat s;
    cv::SVD::compute(N, s);
    if (s.at<double>(2) < .02 * s.at<double>(0))
        return false;
    seed.condition = s.at<double>(0) / s.at<double>(2);
    R u, vt, sign = R::eye();
    V w;
    cv::SVD::compute(H, w, u, vt);
    if (w[2] < 1e-5 * w[0])
        return false;
    if (cv::determinant(u * vt) < 0)
        sign(2, 2) = -1;
    V t;
    cv::solve(N, y, t, cv::DECOMP_SVD);
    seed.pose = Pose(rig::logRotation(u * sign * vt), t);
    return true;
}
} // namespace
Seed initialize(const vector<Pair> &obs, double h, Job &job) {
    require(obs.size() >= 3, "need at least three distinct board normals");
    Seed best;
    double minCost = 1e100;
    cv::RNG rng(427);
    // Generate hypotheses from complete poses. Never count individual laser returns as independent votes.
    auto consider = [&](const vector<int> &ids) {
        Seed s;
        if (!fit(obs, ids, h, s))
            return;
        auto R = s.pose.rot();
        auto t = s.pose.t();
        double cost = 0;
        for (int i = 0; i < int(obs.size()); i++) {
            auto &a = obs[i];
            double angle = norm(R * a.nL - a.nC), gap = std::abs(a.nC.dot(t) + a.dC - h - a.dL);
            double center = norm(R * a.cL + t - a.cC - h * a.nC);
            if (angle < .14 && gap < .09 && center < .30) {
                s.accepted.push_back(i);
                cost += angle + gap + .25 * center;
            }
        }
        if (s.accepted.size() > best.accepted.size() ||
            (s.accepted.size() == best.accepted.size() && cost < minCost)) {
            best = s;
            minCost = cost;
        }
    };
    int n = int(obs.size());
    vector<int> all(n);
    std::iota(all.begin(), all.end(), 0);
    consider(all);
    if (n <= 18) {
        for (int i = 0; i < n; i++) {
            job.check();
            for (int j = 0; j < i; j++)
                for (int k = 0; k < j; k++)
                    consider({i, j, k});
        }
    } else
        for (int it = 0; it < 600; ++it) {
            job.check();
            int a = rng.uniform(0, n), b = rng.uniform(0, n), c = rng.uniform(0, n);
            if (a != b && b != c && c != a)
                consider({a, b, c});
        }
    require(best.accepted.size() >= 3 && best.accepted.size() * 2 > obs.size() &&
                fit(obs, best.accepted, h, best),
            "weak or contradictory plane normals: change pitch, yaw and distance");
    // A fourth column for signed offset diagnoses a wrong surface convention independently of the configured
    // h.
    best.surface = {{"observed_offset_mm", nullptr}, {"inconsistent", nullptr}};
    if (best.accepted.size() >= 5) {
        cv::Mat A(int(best.accepted.size()), 4, CV_64F), B(A.rows, 1, CV_64F), X, s;
        for (int i = 0; i < A.rows; i++) {
            auto &r = obs[best.accepted[i]];
            for (int j = 0; j < 3; j++)
                A.at<double>(i, j) = r.nC[j];
            A.at<double>(i, 3) = -1.;
            B.at<double>(i) = r.dL - r.dC;
        }
        cv::SVD::compute(A, s);
        if (s.at<double>(3) > .01 * s.at<double>(0)) {
            cv::solve(A, B, X, cv::DECOMP_SVD);
            cv::Mat cov = (A.t() * A).inv(cv::DECOMP_SVD);
            double sigma = norm(A * X - B) * sqrt(cov.at<double>(3, 3) / (A.rows - 4));
            best.surface = {{"observed_offset_mm", X.at<double>(3) * 1000},
                            {"offset_se_mm", sigma * 1000},
                            {"inconsistent", std::abs(X.at<double>(3) - h) > std::max(.002, 3. * sigma)}};
        }
    }
    return best;
}
} // namespace studio::lc
