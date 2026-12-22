#include "JointProblem.hpp"
#include "core/CalibrationService.hpp"
namespace studio::lvi {
using rig::require;
void checkRig(const J &cfg) {
    if (!cfg.contains("rig"))
        return;
    auto &group = cfg.at("rig");
    std::set<string> ids{group.at("reference").get<string>()};
    require(!ids.count("") && group.at("members").is_array() && !group.at("members").empty(),
            "empty rig or reference");
    for (auto &m : group.at("members")) {
        string id = m.at("id");
        require(!id.empty() && ids.insert(id).second, "duplicate camera id");
        rig::decode(m.at("T_R_C"));
        require(m.at("clock") == "independent" ||
                    (m.at("clock") == "shared" && !m.value("clock_evidence", "").empty()),
                "independent clock or shared trigger evidence required");
        if (!m.contains("camera"))
            continue;
        require(cfg.at("mode") == "board", "additional direct images require a common board");
        auto &cam = m.at("camera");
        require(cam.at("profile").at("schema_version") == 1, "invalid member calibration");
        auto hash = digest(cam.at("profile").dump());
        require(m.value("profile_digest", hash) == hash, "stale rig intrinsics");
        loadCamera(cam.at("profile"));
    }
}
void JointProblem::prepareMembers() {
    auto &cfg = seed.at("visual").at("request");
    if (!cfg.contains("rig"))
        return;
    reference = cfg.at("rig").at("reference");
    // Member corner pointers must outlive every outer pass and held-out review.
    const auto &visual = seed.at("visual");
    const auto &spec = visual.contains("rig") ? visual.at("rig") : cfg.at("rig");
    vi::Frames fit, score;
    for (auto &f : seed.at("visual").at("timing").at("frames")) {
        int id = f.at("sequence");
        vi::Frame frame{id, f.at("time_ns"), Quatd::Identity(), Vec3::Zero(), nullptr};
        if (train.count(id))
            fit.push_back(frame);
        if (held.count(id))
            score.push_back(frame);
    }
    require(!fit.empty() && !score.empty(), "rig requires camera support and independent scoring frames");
    vi::Installation state;
    state.shift = shift;
    vi::Settings opts{};
    opts.lo = lo;
    opts.hi = hi;
    vi::prepareRig(state, spec, opts, fit, score);
    members = std::move(state.others);
}
void JointProblem::addMembers(ceres::Problem &problem, Spline &path, int pass, Job &job) {
    for (auto &m : members) {
        if (m.train.empty())
            continue;
        double *clock = m.shared ? &shift : &m.shift;
        if (!m.shared) {
            problem.AddParameterBlock(clock, 1);
            if (pass < 2)
                problem.SetParameterBlockConstant(clock);
            else {
                problem.SetParameterLowerBound(clock, 0, m.lo * 1e-9);
                problem.SetParameterUpperBound(clock, 0, m.hi * 1e-9);
            }
        }
        int active = 0;
        for (auto &frame : m.train) {
            job.check();
            auto w = path.grid.support(frame.time, m.lo, m.hi);
            require(bool(w), "rig frame outside trajectory");
            vi::CameraSplineFactor f{*w, m.k, {}, sigma, m.rc, m.t};
            auto s = path.at(addNs(frame.time, std::llround(*clock * 1.e9)));
            require(bool(s), "member time unsupported");
            for (auto &p : *frame.corners) {
                Vec3 x(p[1].get<double>(), p[2].get<double>(), p[3].get<double>());
                Vec3 local = m.rc.conjugate() * (ic.conjugate() * (s->q.conjugate() * (x - s->p) - t) - m.t);
                double u = p[4], v = p[5];
                P pixel;
                if (!m.k.project({local.x(), local.y(), local.z()}, pixel))
                    continue;
                if (pass >= 2 && hypot(pixel.x - u, pixel.y - v) > std::max(4., 10 * sigma))
                    continue;
                f.points.push_back({x, u, v});
            }
            int n = int(f.points.size());
            if (n < 8)
                continue;
            auto cost = new ceres::DynamicAutoDiffCostFunction<vi::CameraSplineFactor, 8>(
                new vi::CameraSplineFactor(std::move(f)));
            auto x = path.blocks(*w);
            for (int j = 0; j < w->count; j++)
                cost->AddParameterBlock(4);
            for (int j = 0; j < w->count; j++)
                cost->AddParameterBlock(3);
            for (int j : {4, 3, 1})
                cost->AddParameterBlock(j);
            x.insert(x.end(), {ic.coeffs().data(), t.data(), clock});
            cost->SetNumResiduals(2 * n);
            auto b = problem.AddResidualBlock(cost, new ceres::HuberLoss(2. * sqrt(double(n))), x);
            factors.push_back({b, "camera/" + m.id, frame.time, frame.id});
            ++active;
        }
        require(active >= 8 && active * 4 >= m.train.size() * 3, "rig support lost for " + m.id);
    }
}
J JointProblem::memberReport(const Spline &path, const J &result) const {
    auto root = mount();
    bool primary = omit != "camera";
    J cameras = J::object();
    cameras[reference] = {{"direct", primary},
                          {"source", primary ? "reference" : "ablation"},
                          {"delta_ms", shift * 1.e3},
                          {"T_I_C", rig::matrix(root)},
                          {"T_C_I", rig::matrix(rig::inverse(root))},
                          {"fit_points", result.at("visual_fit").at("count")},
                          {"holdout_rms_px", result.at("visual_holdout").at("rms_px")}};
    int count = primary ? 1 : 0;
    bool check = false;
    for (auto &m : members) {
        auto r = logSO3(m.rc);
        auto p = rig::compose(root, Pose({r.x(), r.y(), r.z()}, {m.t.x(), m.t.y(), m.t.z()}));
        bool direct = primary && !m.train.empty();
        double delta = m.shared ? shift : m.shift;
        Ns offset = std::llround(delta * 1e9);
        int fit = 0, total = 0;
        double ss = 0;
        J ids = J::array();
        if (direct) {
            ++count;
            fit = result.at("graph").at("modalities").at("camera/" + m.id).at("rows").get<int>() / 2;
            for (auto &f : m.score) {
                auto s = path.at(addNs(f.time, offset));
                require(bool(s), "member score lacks pose");
                ids.push_back(f.id);
                for (auto &u : *f.corners) {
                    Vec3 x(u[1].get<double>(), u[2].get<double>(), u[3].get<double>());
                    Vec3 v = m.rc.conjugate() * (ic.conjugate() * (s->q.conjugate() * (x - s->p) - t) - m.t);
                    P px;
                    require(m.k.project({v.x(), v.y(), v.z()}, px), "invalid member projection");
                    double dx = u[4].get<double>() - px.x, dy = u[5].get<double>() - px.y;
                    ss += dx * dx + dy * dy;
                    ++total;
                }
            }
            if (ids.size() < 2 || !total || sqrt(ss / total) >= 2 ||
                (!m.shared && (offset - m.lo < 10000 || m.hi - offset < 10000)))
                check = true;
        }
        cameras[m.id] = {{"direct", direct},
                         {"source", direct ? "raw_corners" : "rig_derived"},
                         {"clock", m.shared ? "shared" : "independent"},
                         {"delta_ms", direct || m.shared ? J(delta * 1.e3) : J(nullptr)},
                         {"reason", m.reason},
                         {"T_I_C", rig::matrix(p)},
                         {"T_C_I", rig::matrix(rig::inverse(p))},
                         {"fit_points", fit},
                         {"score_ids", ids},
                         {"holdout_rms_px", total ? J(sqrt(ss / total)) : J(nullptr)}};
    }
    return {{"cameras", std::move(cameras)},
            {"direct_count", count},
            {"reference", reference},
            {"review_rig", check}};
}
} // namespace studio::lvi
