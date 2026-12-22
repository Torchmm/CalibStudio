#include "ImuFactors.hpp"
namespace studio::trajectory {
namespace {
void check(bool ok, const char *why) {
    if (!ok)
        throw std::invalid_argument(why);
}
void positive(Vec3 x) {
    check(x.allFinite() && x.minCoeff() > 0, "expected positive standard deviations");
}
} // namespace
Spline::Spline(Grid g) : grid(g) {
    grid.support(grid.start);
    p.resize(g.controls, Vec3::Zero());
    q.resize(g.controls, Quatd::Identity());
}
std::vector<double *> Spline::blocks(const Window &w) {
    check(w.count >= 4 && w.first >= 0 && w.first <= grid.controls - w.count && grid.step == w.step,
          "incompatible support");
    std::vector<double *> out;
    for (int i = 0; i < w.count; i++)
        out.push_back(q[w.first + i].coeffs().data());
    for (int i = 0; i < w.count; i++)
        out.push_back(p[w.first + i].data());
    return out;
}
std::optional<State<double>> Spline::at(Ns t) const {
    auto w = grid.support(t);
    if (!w)
        return {};
    std::array<Vec3, 4> x;
    std::array<Quatd, 4> r;
    std::copy_n(p.begin() + w->first, 4, x.begin());
    std::copy_n(q.begin() + w->first, 4, r.begin());
    return evaluate(x, r, w->u(0., 0), w->seconds());
}
Vec3 Noise::sigma(double dt, bool randomWalk) const {
    check(dt > 0 && std::isfinite(dt), "invalid sampling period");
    Vec3 result = randomWalk ? walk : density;
    result *= randomWalk ? std::sqrt(dt) : 1. / std::sqrt(dt);
    positive(result);
    return result;
}
ceres::LossFunction *Penalty::loss() const {
    check(std::isfinite(huber) && huber >= 0, "invalid Huber scale");
    return huber > 0 ? new ceres::HuberLoss(huber) : nullptr;
}
bool Penalty::accept(double s) const {
    check(std::isfinite(reject) && reject >= 0, "invalid rejection limit");
    return std::isfinite(s) && s >= 0 && (!reject || s <= reject * reject);
}
void Score::record(const Vec3 &r, const Vec3 &sigma, Penalty rule) {
    positive(sigma);
    double z = r.cwiseQuotient(sigma).squaredNorm();
    if (!rule.accept(z)) {
        ++rejected;
        return;
    }
    ++blocks;
    physical2 += r.squaredNorm();
    white2 += z;
    double a = rule.huber;
    cost += a > 0 && z > a * a ? a * (std::sqrt(z) - .5 * a) : .5 * z;
}
Bias::Bias(Ns a, Ns b, Ns h, Vec3 value) : first(a), step(h) {
    check(h > 0 && a <= b && value.allFinite(), "invalid bias grid");
    auto span = subtractNs(b, a);
    check(span / h < 10000000, "bias grid too large");
    nodes.resize(std::max<Ns>(2, 1 + span / h + (span % h != 0)), value);
}
int Bias::index(Ns t) const {
    auto rel = subtractNs(t, first);
    check(rel >= 0 && rel / step < Ns(nodes.size()), "outside bias grid");
    return int(std::min<Ns>(rel / step, nodes.size() - 2));
}
double Bias::fraction(Ns t, int i) const {
    check(i == index(t), "wrong bias interval");
    double u = double(subtractNs(t, first) - step * i) / step;
    check(u >= 0 && u <= 1, "cannot extrapolate bias");
    return u;
}
void Bias::connect(ceres::Problem &problem, Noise noise, Penalty rule) {
    auto sigma = noise.sigma(step * 1.e-9, true);
    for (size_t i = 1; i < nodes.size(); i++) {
        auto cost = new ceres::AutoDiffCostFunction<BiasWalk, 3, 3, 3>(new BiasWalk{sigma});
        problem.AddResidualBlock(cost, rule.loss(), nodes[i - 1].data(), nodes[i].data());
    }
}
ceres::ResidualBlockId ImuFactor::add(ceres::Problem &problem, Spline &curve, Bias &bias, Ns stamp,
                                      Vec3 *gravity, Penalty rule) const {
    auto window = curve.grid.support(stamp);
    check(window.has_value(), "IMU outside spline support");
    check(!acceleration || gravity, "missing gravity");
    positive(sigma);
    auto blocks = curve.blocks(*window);
    int i = bias.index(stamp);
    auto u = bias.fraction(stamp, i);
    blocks.push_back(bias.nodes[i].data());
    blocks.push_back(bias.nodes[i + 1].data());
    if (acceleration)
        blocks.push_back(gravity->data());
    auto cost = new ceres::DynamicAutoDiffCostFunction<ImuFactor, 8>(
        new ImuFactor{*window, measurement, sigma, u, acceleration});
    for (int k = 0; k < int(blocks.size()); k++)
        cost->AddParameterBlock(k < 4 ? 4 : 3);
    cost->SetNumResiduals(3);
    return problem.AddResidualBlock(cost, rule.loss(), blocks);
}
void registerSpline(ceres::Problem &problem, Spline &s) {
    for (auto &q : s.q) {
        check(std::abs(q.norm() - 1.) < 1.e-8, "rotation control is not unit");
        problem.AddParameterBlock(q.coeffs().data(), 4, new ceres::EigenQuaternionManifold);
    }
    for (auto &v : s.p)
        problem.AddParameterBlock(v.data(), 3);
}
void registerGravity(ceres::Problem &problem, Vec3 &g) {
    check(g.allFinite() && g.norm() > 0, "invalid gravity");
    problem.AddParameterBlock(g.data(), 3, new ceres::SphereManifold<3>);
}
std::string termination(const ceres::Solver::Summary &s, size_t before, size_t after, bool boundary) {
    if (!after)
        return "no_samples";
    if (s.termination_type == ceres::USER_FAILURE)
        return "cancelled";
    if (!s.IsSolutionUsable() || !std::isfinite(s.final_cost))
        return "numerical_failure";
    if (after < before * .7)
        return "lost_associations";
    if (boundary)
        return "at_bound";
    if (s.termination_type == ceres::NO_CONVERGENCE)
        return "iteration_limit";
    return "converged";
}
} // namespace studio::trajectory
