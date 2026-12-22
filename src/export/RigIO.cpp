#include "RigIO.hpp"
#include "rig/RigGeometry.hpp"
#include "core/CalibrationService.hpp"
#include "io/PublishDirectory.hpp"
namespace studio {
using namespace mono;
using namespace rig;
J changeReference(const J &solution, const string &reference) {
    require(solution.at("task") == "rig_bundle" && solution.at("poses").contains(reference),
            "unknown reference camera");
    J out = solution;
    if (solution.at("reference") == reference)
        return out;
    auto shift = inverse(decode(solution.at("poses").at(reference)));
    out["reference"] = reference;
    // The optimization parameter axes and initialization tree remain in the original solve gauge.
    out["linearization_reference"] =
        solution.value("linearization_reference", solution.at("reference").get<string>());
    for (auto &[id, m] : out.at("poses").items())
        m = matrix(compose(shift, decode(m)));
    for (auto &b : out.at("boards"))
        b["matrix"] = matrix(compose(shift, decode(b.at("matrix"))));
    return out;
}
J rigExport(const J &solution, const string &reference, const string &from, const string &to) {
    const auto &poses = solution.at("poses");
    require(from != to && poses.contains(from) && poses.contains(to), "choose distinct known cameras");
    auto out = changeReference(solution, reference);
    auto transform = compose(inverse(decode(poses.at(to))), decode(poses.at(from)));
    bool direct = false;
    for (auto &e : solution.at("initialization").at("edges")) {
        if ((e.at("from") == from && e.at("to") == to) || (e.at("from") == to && e.at("to") == from))
            direct = e.at("valid") == true;
    }
    J pair = {{"from", from},
              {"to", to},
              {"matrix", matrix(transform)},
              {"inverse", matrix(inverse(transform))},
              {"baseline_m", norm(transform.t())},
              {"direct_support", direct}};
    return {{"schema_version", 2},
            {"task", "rig_transforms"},
            {"mode", solution.at("mode")},
            {"status", solution.at("status")},
            {"rank_deficient", solution.at("rank_deficient")},
            {"unit", "m"},
            {"reference", reference},
            {"pose_direction", "camera_to_reference"},
            {"poses", out.at("poses")},
            {"profiles", out.at("profiles")},
            {"rig_digest", solution.at("rig_digest")},
            {"bundle_digest", digest(solution.dump())},
            {"pair", pair}};
}
void exportTransforms(const J &transforms, const fs::path &output, Job &job) {
    job.check();
    auto dest = fs::absolute(output).lexically_normal();
    require(!dest.filename().empty() && !fs::exists(dest), "choose a new transform directory");
    auto tmp = dest;
    tmp += ".tmp-" + std::to_string(cv::getTickCount());
    if (!fs::create_directories(tmp))
        throw std::runtime_error("cannot stage transforms");
    try {
        auto file = tmp / "transforms.json";
        writeFile(file, transforms.dump(2));
        auto doc = J::parse(bytes(file));
        auto &pair = doc.at("pair");
        auto via = compose(inverse(decode(doc.at("poses").at(pair.at("to").get<string>()))),
                           decode(doc.at("poses").at(pair.at("from").get<string>())));
        auto direct = decode(pair.at("matrix"));
        require(doc == transforms && norm(via.rot() - direct.rot()) < 1e-7 &&
                    norm(via.t() - direct.t()) < 1e-7,
                "transform readback mismatch");
        publishDirectory(tmp, dest, job);
    } catch (...) {
        std::error_code ec;
        fs::remove_all(tmp, ec);
        throw;
    }
}
J readBundle(const fs::path &directory, const J &snapshot) {
    auto raw = bytes(directory / "bundle.json");
    auto document = J::parse(raw);
    require(document.at("schema_version") == 2 && document.at("task") == "rig_bundle" &&
                document.at("rig_digest") == digest(snapshot.dump()) &&
                document.at("input_profiles") == snapshot.at("profiles"),
            "snapshot or profile mismatch");
    require(document.at("poses").size() == snapshot.at("profiles").size() && document.at("unit") == "m",
            "invalid camera pose set");
    for (auto &[id, p] : snapshot.at("profiles").items()) {
        auto pose = decode(document.at("poses").at(id));
        if (document.at("reference") == id)
            require(norm(pose.rot() - R::eye()) + norm(pose.t()) < 1e-8, "invalid gauge");
    }
    require(document.at("poses").contains(document.at("reference").get<string>()), "missing reference");
    require(bytes(directory / "bundle.sha256") == digest(raw), "missing or invalid bundle checksum");
    return document;
}
} // namespace studio
