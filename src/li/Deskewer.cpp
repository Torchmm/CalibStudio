#include "Deskewer.hpp"
#include "vi/ViState.hpp"
#include "core/CalibrationService.hpp"
#include "io/PublishDirectory.hpp"
#include <iomanip>
namespace studio::li {
using rig::require;
namespace {
V vec(trajectory::Vec3 p) {
    return {p.x(), p.y(), p.z()};
}
string refs(const std::set<int> &refs) {
    string s;
    for (auto n : refs) {
        if (!s.empty())
            s += "|";
        s += std::to_string(n);
    }
    return s;
}
} // namespace
vector<Return> deskew(const Scan &s, const trajectory::Spline &curve, Pose mount, Ns delta, Job &job) {
    auto q = trajectory::expSO3(trajectory::Vec3(mount.a[0], mount.a[1], mount.a[2]));
    auto t = vi::vector3(mount.t());
    auto ref = curve.at(addNs(s.stamp, delta));
    require(bool(ref), "scan outside trajectory support");
    trajectory::Quatd rw = ref->q * q;
    trajectory::Vec3 center = ref->p + ref->q * t;
    vector<Return> out;
    out.reserve(s.points.size());
    for (auto &p : s.points) {
        if (out.size() % 2048 == 0)
            job.check();
        require(bool(p.time), "original point timestamp required");
        auto state = curve.at(addNs(*p.time, delta));
        require(bool(state), "point outside trajectory support");
        auto x = vi::vector3(p.xyz);
        trajectory::Vec3 origin = state->p + state->q * t;
        trajectory::Vec3 world = origin + state->q * (q * x);
        out.push_back(
            {p, vec(world), vec(rw.conjugate() * (world - center)), vec(center + rw * x), vec(origin)});
    }
    return out;
}
trajectory::Spline curveFromSeed(const J &seed, const Pose &mount, Ns delta, int stepMs) {
    auto &poses = seed.at("trajectory");
    require(poses.size() >= 4 && stepMs >= 5 && stepMs <= 200,
            "insufficient odometry support or invalid knot spacing");
    vi::Frames frames;
    for (auto &item : poses) {
        auto p = rig::decode(item.at("T_W_L"));
        Ns ts = item.at("stamp_ns");
        require(frames.empty() || ts > frames.back().time, "out of order trajectory");
        frames.push_back({item.at("index"), ts, trajectory::expSO3(trajectory::Vec3(p.a[0], p.a[1], p.a[2])),
                          vi::vector3(p.t()), nullptr});
    }
    vi::Installation state;
    state.ic = trajectory::expSO3(trajectory::Vec3(mount.a[0], mount.a[1], mount.a[2]));
    state.lever = vi::vector3(mount.t());
    state.shift = delta * 1e-9;
    Ns step = Ns(stepMs) * 1000000;
    Ns first = addNs(addNs(frames.front().time, delta), -300000000);
    auto duration = addNs(subtractNs(frames.back().time, frames.front().time), 600000000);
    require(duration / step < 1000000, "split long recordings before deskew");
    trajectory::Spline path({first, step, int(duration / step) + 5});
    vi::interpolate(path, state, frames);
    return path;
}
J read(const fs::path &dir) {
    auto raw = bytes(dir / "li.json");
    require(digest(raw) == bytes(dir / "li.sha256"), "LI fingerprint mismatch");
    auto d = J::parse(raw);
    if (d.contains("files"))
        for (auto &[key, value] : d.at("files").items()) {
            auto file = fs::u8path(key);
            require(file.filename() == file && digest(bytes(dir / file)) == value, "LI output damaged");
        }
    return d;
}
J compensate(const J &seed, const fs::path &base, const fs::path &dest, Job &job) {
    require(seed.at("task") == "li_seed", "LI initialization required");
    auto &cfg = seed.at("request");
    auto index = base / fs::u8path(cfg.at("cloud").get<string>());
    require(bytes(index / "cloud.sha256") == seed.at("index_digest"), "changed scan index");
    auto scans = readScans(cfg, base, job, 0);
    bool inertial = seed.at("usable");
    Pose mount;
    Ns delta = 0;
    if (inertial) {
        mount = rig::decode(seed.at("T_I_L"));
        delta = std::llround(seed.at("delta_ms").get<double>() * 1.e6);
    }
    auto curve = curveFromSeed(seed, mount, delta, cfg.value("step_ms", 40));
    require(!dest.filename().empty() && !fs::exists(dest), "new deskew directory required");
    auto tmp = dest;
    tmp += ".tmp-" + std::to_string(cv::getTickCount());
    require(fs::create_directories(tmp), "cannot stage compensated scans");
    try {
        J metadata = J::array(), files = J::object();
        Sweeps sweeps;
        std::set<int> even, odd;
        for (auto &p : seed.at("trajectory")) {
            int i = p.at("index");
            auto &s = scans.at(i);
            require(s.id == p.at("id") && s.stamp == p.at("stamp_ns"), "different scan or reference time");
            job.check("逐点运动补偿 " + s.id);
            int k = int(sweeps.size());
            (k % 2 ? odd : even).insert(k);
            auto rows = deskew(s, curve, mount, delta, job);
            string name = "deskew-" + std::to_string(k) + ".csv";
            std::ostringstream csv;
            csv << "source_index,stamp_ns,x_m,y_m,z_m,ref_x_m,ref_y_m,ref_z_m,ring\n"
                << std::setprecision(10);
            for (auto &r : rows) {
                auto &v = r.raw;
                csv << v.index << "," << *v.time;
                for (auto pt : {v.xyz, r.ref})
                    for (int j = 0; j < 3; j++)
                        csv << "," << pt[j];
                csv << ",";
                if (v.ring)
                    csv << *v.ring;
                csv << "\n";
            }
            writeFile(tmp / name, csv.str());
            files[name] = digest(csv.str());
            metadata.push_back({{"id", s.id},
                                {"source_scan", i},
                                {"midpoint_ns", s.stamp},
                                {"points", rows.size()},
                                {"file", name}});
            sweeps.push_back(std::move(rows));
        }
        std::ofstream stream(tmp / "associations.csv", std::ios::binary);
        stream
            << "scan,source_index,reference_scans,cell_m,sigma_m,nx,ny,nz,cx_m,cy_m,cz_m,before_m,after_m\n"
            << std::setprecision(12);
        J scores = J::array();
        for (int k = 0; k < 2; k++) {
            auto links = associate(sweeps, k ? even : odd, k ? odd : even, job);
            auto score = summarize(links);
            score["query"] = k ? "even" : "odd";
            scores.push_back(score);
            for (auto &link : links) {
                stream << link.scan << "," << sweeps[link.scan][link.point].raw.index << ","
                       << refs(link.sources) << "," << link.cell << "," << link.sigma;
                for (auto x : {link.normal, link.center})
                    for (int j = 0; j < 3; j++)
                        stream << "," << x[j];
                stream << "," << link.before << "," << link.after << "\n";
            }
        }
        stream.close();
        require(bool(stream), "association write failed");
        files["associations.csv"] = digest(bytes(tmp / "associations.csv"));
        J r = {{"task", "li_deskew"},
               {"schema_version", 2},
               {"verified", false},
               {"inertial_seed", inertial},
               {"T_I_L", seed.at("T_I_L")},
               {"delta_ms", seed.at("delta_ms")},
               {"index_digest", seed.at("index_digest")},
               {"seed_digest", digest(seed.dump())},
               {"scans", metadata},
               {"scores", scores},
               {"files", files},
               {"state", "compensated"}};
        auto raw = r.dump();
        writeFile(tmp / "li.json", raw);
        writeFile(tmp / "li.sha256", digest(raw));
        require(read(tmp) == r, "deskew readback failed");
        publishDirectory(tmp, dest, job);
        return r;
    } catch (...) {
        std::error_code ec;
        fs::remove_all(tmp, ec);
        throw;
    }
}
} // namespace studio::li
