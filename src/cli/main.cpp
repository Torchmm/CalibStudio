#include "core/CalibrationService.hpp"
#include "capture/Recorder.hpp"
#include "capture/Coach.hpp"
#ifdef _WIN32
#include <io.h>
#include <fcntl.h>
#endif
#include "app/Capabilities.hpp"
#include "app/CalibrationService.hpp"
#include "storage/ProjectStore.hpp"
#include "storage/DependencyGraph.hpp"
#include "storage/RunStore.hpp"
#include "streams/ImageSource.hpp"
#include "streams/PcdReader.hpp"
#include "streams/BridgeReader.hpp"
#include "time/Diagnostics.hpp"
#include "time/LagSearch.hpp"
#include "trajectory/Selection.hpp"
#include "vi/Allan.hpp"
#include "vi/HandEyeSeed.hpp"
#include "vi/ViSolver.hpp"
#include "lvi/JointProblem.hpp"
#include "lvi/MotionProjection.hpp"
#include "export/ExternalRun.hpp"
#include "validation/JointChecks.hpp"
#include "validation/Observability.hpp"
#include "validation/ViChecks.hpp"
#include "validation/LcChecks.hpp"
#include "li/LiSolver.hpp"
#include "validation/LiChecks.hpp"
#include "export/KalibrIO.hpp"
#include "app/TransformService.hpp"
#include "target/TargetRegistry.hpp"
#include "rig/GroupBuilder.hpp"
#include "rig/PairSolver.hpp"
#include "rig/RigInitializer.hpp"
#include "rig/RigBundle.hpp"
#include "validation/RigChecks.hpp"
#include "export/RigIO.hpp"
#include "app/RigPreparation.hpp"
#include <csignal>
using namespace mono;
static Job job;
static RunSet queuedSolve(const Request &input, const vector<string> &ids, const string &final,
                          bool jsonEvents) {
    studio::RunQueue queue;
    auto ticket = queue.submit(
        {input, {}},
        [ids, final](Request &r, RunSet &out, Job &token) { out = studio::solveMono(r, ids, final, token); },
        [jsonEvents](studio::JobId id, const string &stage) {
            if (jsonEvents)
                std::cout << J{{"job_id", id}, {"phase", "running"}, {"stage", stage}}.dump() << std::endl;
            else
                std::cerr << stage << std::endl;
        });
    while (ticket.done.wait_for(std::chrono::milliseconds(25)) != std::future_status::ready)
        if (job.cancel)
            ticket.cancel();
    auto &out = ticket.done.get();
    if (job.cancel || out.state == studio::Phase::Cancelled)
        throw Cancelled{};
    if (out.state == studio::Phase::Failed)
        throw std::runtime_error(out.error.dump());
    return out.snapshot->results;
}
static int execute(vector<string> args) {
    if (args.size() < 2 || args[1] == "--help" || (args.size() == 3 && args[2] == "--help")) {
        std::cout
            << "calib_cli doctor [--json]\ncalib_cli migrate --project OLD.json --output NEW_DIR\n"
               "calib_cli inspect --project PROJECT.json [--output NEW_DIR]\n"
               "calib_cli archive --project PROJECT.json --output NEW_DIR [--reconnect DIR]\n"
               "calib_cli import --config IMPORT.json --project NEW_DIR/project.json [--dry-run]\n"
               "calib_cli capture-dataset --input RECORDING --output NEW_DIR\n"
               "calib_cli dataset-read --input DATASET\n"
               "calib_cli devices\n"
               "calib_cli capture-ingest --config SESSION.json --output NEW_DIR\n"
               "calib_cli capture-read --input RECORDING\n"
               "calib_cli capture-recover --input INTERRUPTED --output NEW_DIR\n"
               "calib_cli bridge-read --input BRIDGE_DIR\n"
               "calib_cli cloud-index --config INPUT.json --output NEW_DIR\n"
               "calib_cli cloud-block --input INDEX --scan N --block N\n"
               "calib_cli kalibr-export --input VI_DIR --output NEW_DIR\n"
               "calib_cli kalibr-compare --input VI_DIR --external EXTERNAL_DIR --output NEW_DIR\n"
               "calib_cli vi-check --input VI_DIR [--compare OTHER_DIR] [--camera ID] [--rx-deg D ... "
               "--dx-mm MM ... --dt-ms MS]\n"
               "calib_cli scene-check --config INPUT.json\n"
               "calib_cli ikalibr-replay --input JOINT_DIR --external RUN --config REVIEW.json --output "
               "NEW_DIR\n"
               "calib_cli lvi-check --input JOINT_DIR --config CHECK.json --output NEW_DIR\n"
               "calib_cli lvi-read --input REPORT_DIR --config ORIGINAL.json\n"
               "calib_cli lvi-info --input JOINT_DIR [--config PRIOR_SIGMA.json]\n"
               "calib_cli lvi-project --input JOINT_DIR --config REVIEW.json --output NEW_DIR\n"
               "calib_cli lvi --config JOINT.json --output NEW_DIR\n"
               "calib_cli lvi-seed --config JOINT.json --output NEW_DIR\n"
               "calib_cli li-check --input LI_DIR [--compare OTHER_DIR]\n"
               "calib_cli li --config INPUT.json --output NEW_DIR\n"
               "calib_cli li-deskew --config INPUT.json --seed SEED_DIR --output NEW_DIR\n"
               "calib_cli li-seed --config INPUT.json --output NEW_DIR\n"
               "calib_cli lc-check --input PLANES --solution SOLVED --output NEW_DIR\n"
               "calib_cli lc --config INPUT.json --output NEW_DIR\n"
               "calib_cli lc-solve --input PLANES --output NEW_DIR\n"
               "calib_cli lc-extract --config INPUT.json --output NEW_DIR\n"
               "calib_cli vi-solve --config INPUT.json --output NEW_DIR\n"
               "calib_cli vi-seed --config INPUT.json --output NEW_DIR\n"
               "calib_cli trajectory-check --config INPUT.json\n"
               "calib_cli board-motion --config INPUT.json\n"
               "calib_cli timecheck --config INPUT.json --output NEW_DIR\n"
               "calib_cli allan --config INPUT.json --output NEW_DIR\n"
               "calib_cli channels --config INPUT.json --output NEW_DIR\n"
               "calib_cli rig-export --input PREPARED --bundle BUNDLE --reference ID --cameras A B --output "
               "NEW_DIR\n"
               "calib_cli rig-check --input PREPARED --bundle BUNDLE --cameras A B --output NEW_DIR "
               "[--baseline-mm N]\n"
               "calib_cli rig-bundle --input PREPARED --reference ID --output NEW_DIR [--priors FILE] [graph "
               "options]\n"
               "calib_cli rig-graph --input PREPARED --reference ID [--dataset-review] [--ignore A B] "
               "[--remove INDEX]\n"
               "calib_cli rig-pair --input PREPARED --output NEW_DIR [--baseline-mm N | --dataset-review]\n"
               "calib_cli rig-groups --config RIG.json (--dry-run | --output NEW_DIR [--reuse OLD_DIR])\n"
               "calib_cli target --config TARGET.json --output NEW_DIR [--image PHOTO]\n"
               "calib_cli transform --config TRANSFORM.json\n"
               "calib_cli recover --project PROJECT.json\n"
               "calib_cli mono --project PROJECT.json --model ID|all [--dry-run]\n"
               "calib_cli mono --images DIR [--config JSON] --board 9x6 --square-mm 30 --model "
               "all|pinhole_radtan|opencv_fisheye|double_sphere|eucm --output NEW_DIR [--manifest CSV] "
               "[--seed N] [--no-cache] [--final-model auto|ID] [--rectify] [--save-project] [--dry-run]\n"
               "Config: optional measurement_roi [x,y,width,height] in raw pixels (diagnostic "
               "only)\ncalib_cli rectify "
               "--calibration JSON --image FILE --output NEW.png [--hfov 90 --yaw 0 --pitch 0]\n";
        return args.size() < 2 ? 2 : 0;
    }
    int code = 2;
    try {
        if (args[1] == "capture-dataset" || args[1] == "dataset-read") {
            bool save = args[1] == "capture-dataset";
            if (args.size() != (save ? 6 : 4) || args[2] != "--input" || (save && args[4] != "--output"))
                throw std::invalid_argument("invalid dataset arguments");
            auto path = fs::u8path(args[3]);
            auto result = save ? studio::capture::materialize(path, fs::u8path(args[5]), job)
                               : studio::capture::readDataset(path, job);
            result.erase("files");
            std::cout << result.dump() << std::endl;
            return 0;
        }
        if (args[1] == "devices" && args.size() == 2) {
            std::cout << studio::capture::devices().dump() << std::endl;
            return 0;
        }
        if (args[1] == "capture-ingest" || args[1] == "capture-read" || args[1] == "capture-recover") {
            bool input = args[1] == "capture-ingest", inspect = args[1] == "capture-read";
            if (args.size() != (inspect ? 4 : 6) || args[2] != (input ? "--config" : "--input") ||
                (!inspect && args[4] != "--output"))
                throw std::invalid_argument("invalid capture command");
            auto path = fs::u8path(args[3]);
            J result;
            if (input) {
#ifdef _WIN32
                _setmode(_fileno(stdin), _O_BINARY);
#endif
                result = studio::capture::record(J::parse(bytes(path)), fs::u8path(args[5]), std::cin, job);
            } else if (inspect)
                result = studio::capture::inspect(path, job);
            else
                result = studio::capture::recover(path, fs::u8path(args[5]), job);
            std::cout << result.dump() << std::endl;
            return 0;
        }
        if (args[1] == "bridge-read") {
            if (args.size() != 4 || args[2] != "--input")
                throw std::invalid_argument("bridge-read --input BRIDGE_DIR");
            std::signal(SIGINT, [](int) { job.cancel = true; });
            std::cout << studio::verifyBridge(fs::u8path(args[3]), job).dump() << std::endl;
            return 0;
        }
        if (args[1] == "cloud-index") {
            if (args.size() != 6 || args[2] != "--config" || args[4] != "--output")
                throw std::invalid_argument("cloud-index --config INPUT.json --output NEW_DIR");
            std::signal(SIGINT, [](int) { job.cancel = true; });
            auto file = fs::u8path(args[3]);
            auto report =
                studio::indexCloud(J::parse(bytes(file)), file.parent_path(), fs::u8path(args[5]), job);
            std::cout << report.dump() << std::endl;
            return 0;
        }
        if (args[1] == "cloud-block") {
            if (args.size() != 8 || args[2] != "--input" || args[4] != "--scan" || args[6] != "--block")
                throw std::invalid_argument("cloud-block --input INDEX --scan N --block N");
            auto dir = fs::u8path(args[3]);
            auto points = studio::cloudBlock(dir, studio::openCloud(dir), studio::parseTime(args[5]),
                                             studio::parseTime(args[7]), job);
            J rows = J::array();
            for (auto &point : points)
                rows.push_back(studio::describePoint(point));
            std::cout << J{{"points", std::move(rows)}}.dump() << std::endl;
            return 0;
        }
        if (args[1] == "kalibr-export" || args[1] == "kalibr-compare") {
            bool compare = args[1] == "kalibr-compare";
            if (args.size() != (compare ? 8 : 6) || args[2] != "--input" ||
                args[args.size() - 2] != "--output" || (compare && args[4] != "--external"))
                throw std::invalid_argument("kalibr-export/compare arguments");
            auto src = fs::u8path(args[3]), dst = fs::u8path(args.back());
            auto out = compare ? studio::kalibr::compare(src, fs::u8path(args[5]), dst, job)
                               : studio::kalibr::exchange(src, dst, job);
            std::cout << out.dump() << std::endl;
            return 0;
        }
        if (args[1] == "vi-check") {
            if (args.size() < 4 || args.size() % 2 || args[2] != "--input")
                throw std::invalid_argument("vi-check --input VI_DIR [options]");
            auto d = studio::vi::readResult(fs::u8path(args[3]));
            J other;
            string id;
            studio::vi::Perturbation p;
            std::map<string, double *> fields = {{"--rx-deg", &p.degrees[0]}, {"--ry-deg", &p.degrees[1]},
                                                 {"--rz-deg", &p.degrees[2]}, {"--dx-mm", &p.mm[0]},
                                                 {"--dy-mm", &p.mm[1]},       {"--dz-mm", &p.mm[2]},
                                                 {"--dt-ms", &p.ms}};
            std::set<string> used;
            for (size_t i = 4; i < args.size(); i += 2) {
                auto arg = args[i], value = args[i + 1];
                if (!used.insert(arg).second)
                    throw std::invalid_argument("duplicate option");
                if (arg == "--compare")
                    other = studio::vi::readResult(fs::u8path(value));
                else if (arg == "--camera")
                    id = value;
                else {
                    size_t end;
                    double n = std::stod(value, &end);
                    if (end != value.size() || !fields.count(arg))
                        throw std::invalid_argument("invalid vi-check argument");
                    *fields.at(arg) = n;
                }
            }
            std::cout << studio::vi::check(d, other, id, p).dump() << std::endl;
            return 0;
        }
        if (args[1] == "scene-check") {
            if (args.size() != 4 || args[2] != "--config")
                throw std::invalid_argument("scene-check --config INPUT.json");
            auto p = fs::u8path(args[3]);
            std::cout << studio::validation::inspectScene(J::parse(bytes(p)), p.parent_path(), job).dump()
                      << std::endl;
            return 0;
        }
        if (args[1] == "ikalibr-replay") {
            if (args.size() != 10 || args[2] != "--input" || args[4] != "--external" ||
                args[6] != "--config" || args[8] != "--output")
                throw std::invalid_argument(
                    "ikalibr-replay --input JOINT_DIR --external RUN --config REVIEW.json --output NEW_DIR");
            auto path = fs::absolute(fs::u8path(args[7]));
            auto candidate = studio::external::read(fs::u8path(args[5]));
            auto r = studio::external::replay(studio::lvi::read(fs::u8path(args[3])), candidate,
                                              J::parse(bytes(path)), path.parent_path(), job);
            studio::lvi::writeProjection(r, fs::u8path(args[9]), job);
            std::cout << r.data.at("difference").dump() << std::endl;
            return 0;
        }
        if (args[1] == "lvi-check" || args[1] == "lvi-read") {
            bool save = args[1] == "lvi-check";
            if (args.size() != (save ? 8 : 6) || args[2] != "--input" || args[4] != "--config" ||
                (save && args[6] != "--output"))
                throw std::invalid_argument("expected --input DIR --config JSON [--output NEW_DIR]");
            auto input = fs::u8path(args[3]), config = fs::u8path(args[5]);
            auto result = save ? studio::lvi::packCheck(input, config, fs::u8path(args[7]), job)
                               : studio::lvi::readCheck(input, config, job);
            std::cout << result.dump() << std::endl;
            return 0;
        }
        if (args[1] == "lvi-info") {
            if ((args.size() != 4 && args.size() != 6) || args[2] != "--input" ||
                (args.size() == 6 && args[4] != "--config"))
                throw std::invalid_argument("lvi-info --input JOINT_DIR [--config PRIOR_SIGMA.json]");
            auto p = args.size() == 6 ? J::parse(bytes(fs::u8path(args[5]))) : J::object();
            std::cout << studio::validation::report(studio::lvi::read(fs::u8path(args[3])), p).dump()
                      << std::endl;
            return 0;
        }
        if (args[1] == "lvi-project") {
            if (args.size() != 8 || args[2] != "--input" || args[4] != "--config" || args[6] != "--output")
                throw std::invalid_argument(
                    "lvi-project --input JOINT_DIR --config REVIEW.json --output NEW_DIR");
            auto cfg = fs::u8path(args[5]);
            auto view = studio::lvi::project(studio::lvi::read(fs::u8path(args[3])), J::parse(bytes(cfg)),
                                             cfg.parent_path(), job);
            studio::lvi::writeProjection(view, fs::u8path(args[7]), job);
            view.data.erase("hits");
            std::cout << view.data.dump() << std::endl;
            return 0;
        }
        if (args[1] == "lvi") {
            if (args.size() != 6 || args[2] != "--config" || args[4] != "--output")
                throw std::invalid_argument("lvi --config JOINT.json --output NEW_DIR");
            auto path = fs::u8path(args[3]);
            auto r = studio::lvi::solve(J::parse(bytes(path)), path.parent_path(), job);
            studio::lvi::save(r, fs::u8path(args[5]), job);
            J summary;
            for (auto key : {"joint", "kind", "status", "T_I_L", "T_I_C", "laser_ms", "camera_ms"})
                if (r.contains(key))
                    summary[key] = r.at(key);
            std::cout << summary.dump() << std::endl;
            return 0;
        }
        if (args[1] == "lvi-seed") {
            if (args.size() != 6 || args[2] != "--config" || args[4] != "--output")
                throw std::invalid_argument("lvi-seed --config JOINT.json --output NEW_DIR");
            auto path = fs::u8path(args[3]);
            auto result = studio::lvi::initialize(J::parse(bytes(path)), path.parent_path(), job);
            studio::lvi::save(result, fs::u8path(args[5]), job);
            result.erase("visual");
            result.erase("laser");
            std::cout << result.dump() << std::endl;
            return 0;
        }
        if (args[1] == "li-check") {
            if ((args.size() != 4 && args.size() != 6) || args[2] != "--input" ||
                (args.size() == 6 && args[4] != "--compare"))
                throw std::invalid_argument("li-check --input LI_DIR [--compare OTHER_DIR]");
            auto first = studio::li::read(fs::u8path(args[3]));
            J other;
            if (args.size() == 6)
                other = studio::li::read(fs::u8path(args[5]));
            std::cout << studio::li::checks(first, other).dump() << std::endl;
            return 0;
        }
        if (args[1] == "li") {
            if (args.size() != 6 || args[2] != "--config" || args[4] != "--output")
                throw std::invalid_argument("li --config INPUT.json --output NEW_DIR");
            auto file = fs::u8path(args[3]);
            auto init = studio::li::seed(J::parse(bytes(file)), file.parent_path(), job);
            code = 4;
            if (init.at("usable") == false) {
                studio::li::publish(init, fs::u8path(args[5]), job);
                std::cout << J{{"usable", false}, {"reason", init.at("reason")}}.dump() << std::endl;
                return 4;
            }
            auto d = studio::li::solve(init, file.parent_path(), job);
            d["initializer"] = std::move(init);
            code = 7;
            studio::li::publish(d, fs::u8path(args[5]), job);
            std::cout << J{{"usable", d.at("usable")},
                           {"T_I_L", d.at("T_I_L")},
                           {"delta_ms", d.at("delta_ms")},
                           {"fit", d.at("fit")},
                           {"holdout", d.at("holdout")}}
                             .dump()
                      << std::endl;
            return d.at("usable") == true ? 0 : 4;
        }
        if (args[1] == "li-deskew") {
            if (args.size() != 8 || args[2] != "--config" || args[4] != "--seed" || args[6] != "--output")
                throw std::invalid_argument("li-deskew --config INPUT.json --seed SEED_DIR --output NEW_DIR");
            auto file = fs::u8path(args[3]);
            auto init = studio::li::read(fs::u8path(args[5]));
            if (init.at("request") != J::parse(bytes(file)))
                throw std::invalid_argument("LI request changed");
            auto d = studio::li::compensate(init, file.parent_path(), fs::u8path(args[7]), job);
            std::cout << d.at("scores").dump() << std::endl;
            return 0;
        }
        if (args[1] == "li-seed") {
            if (args.size() != 6 || args[2] != "--config" || args[4] != "--output")
                throw std::invalid_argument("li-seed --config INPUT.json --output NEW_DIR");
            auto file = fs::u8path(args[3]);
            auto d = studio::li::seed(J::parse(bytes(file)), file.parent_path(), job);
            code = 7;
            studio::li::publish(d, fs::u8path(args[5]), job);
            std::cout << J{{"usable", d.at("usable")},
                           {"reason", d.at("reason")},
                           {"segment", d.at("longest_segment")},
                           {"delta_ms", d.at("delta_ms")}}
                             .dump()
                      << std::endl;
            return d.at("usable") == true ? 0 : 4;
        }
        if (args[1] == "lc-check" || args[1] == "lc") {
            J data, sol;
            if (args[1] == "lc") {
                if (args.size() != 6 || args[2] != "--config" || args[4] != "--output")
                    throw std::invalid_argument("lc --config INPUT.json --output NEW_DIR");
                auto file = fs::u8path(args[3]);
                data = studio::lc::extract(J::parse(bytes(file)), file.parent_path(), job);
                code = 4;
                sol = studio::lc::solve(data, job);
            } else {
                if (args.size() != 8 || args[2] != "--input" || args[4] != "--solution" ||
                    args[6] != "--output")
                    throw std::invalid_argument("lc-check --input PLANES --solution SOLVED --output NEW_DIR");
                data = studio::lc::load(fs::u8path(args[3]));
                sol = studio::lc::load(fs::u8path(args[5]));
            }
            code = 5;
            auto r = studio::lc::check(data, sol, fs::u8path(args.back()), job);
            std::cout
                << J{{"T_C_L", r.at("T_C_L")}, {"holdout", r.at("holdout")}, {"fit", r.at("fit")}}.dump()
                << std::endl;
            return 0;
        }
        if (args[1] == "lc-solve") {
            if (args.size() != 6 || args[2] != "--input" || args[4] != "--output")
                throw std::invalid_argument("lc-solve --input PLANES --output NEW_DIR");
            auto input = studio::lc::load(fs::u8path(args[3]));
            code = 4;
            auto r = studio::lc::solve(input, job);
            code = 7;
            studio::lc::save(r, fs::u8path(args[5]), job);
            std::cout << r.dump() << std::endl;
            return 0;
        }
        if (args[1] == "lc-extract") {
            if (args.size() != 6 || args[2] != "--config" || args[4] != "--output")
                throw std::invalid_argument("lc-extract --config INPUT.json --output NEW_DIR");
            if (fs::exists(fs::u8path(args[5])))
                throw std::invalid_argument("new lc directory required");
            auto file = fs::u8path(args[3]);
            auto out = studio::lc::extract(J::parse(bytes(file)), file.parent_path(), job);
            studio::lc::save(out, fs::u8path(args[5]), job);
            std::cout << J{{"valid", out.at("valid")}, {"groups", out.at("groups").size()}}.dump()
                      << std::endl;
            return 0;
        }
        if (args[1] == "vi-solve") {
            if (args.size() != 6 || args[2] != "--config" || args[4] != "--output")
                throw std::invalid_argument("vi-solve --config INPUT.json --output NEW_DIR");
            auto file = fs::u8path(args[3]);
            auto out = studio::vi::solve(J::parse(bytes(file)), file.parent_path(), job);
            studio::vi::save(out, fs::u8path(args[5]), job);
            out["holdout_rms_px"] = out.at("holdout").at("rms_px");
            for (auto key : {"training", "holdout", "seed"})
                out.erase(key);
            std::cout << out.dump() << std::endl;
            return 0;
        }
        if (args[1] == "vi-seed") {
            if (args.size() != 6 || args[2] != "--config" || args[4] != "--output")
                throw std::invalid_argument("vi-seed --config INPUT.json --output NEW_DIR");
            auto file = fs::u8path(args[3]);
            auto out = studio::vi::seed(J::parse(bytes(file)), file.parent_path(), job);
            studio::vi::saveSeed(out, fs::u8path(args[5]), job);
            out.erase("timing");
            out.erase("request");
            std::cout << out.dump() << std::endl;
            return 0;
        }
        if (args[1] == "trajectory-check") {
            if (args.size() != 4 || args[2] != "--config")
                throw std::invalid_argument("trajectory-check --config INPUT.json");
            auto file = fs::u8path(args[3]);
            auto channels = studio::analyzeChannels(J::parse(bytes(file)), file.parent_path(), job);
            if (channels.streams.size() != 1)
                throw std::invalid_argument("single IMU source required");
            std::cout << studio::trajectory::compareKnots(channels.streams.front(), job).dump() << std::endl;
            return 0;
        }
        if (args[1] == "board-motion") {
            if (args.size() != 4 || args[2] != "--config")
                throw std::invalid_argument("board-motion --config INPUT.json");
            auto file = fs::u8path(args[3]);
            auto result = studio::boardRates(J::parse(bytes(file)).at("camera"), file.parent_path(), job);
            std::cout << J{{"rates", result.rates.size()}, {"frames", std::move(result.frames)}}.dump()
                      << std::endl;
            return 0;
        }
        if (args[1] == "timecheck") {
            if (args.size() != 6 || args[2] != "--config" || args[4] != "--output")
                throw std::invalid_argument("timecheck --config INPUT.json --output NEW_DIR");
            std::signal(SIGINT, [](int) { job.cancel = true; });
            auto file = fs::u8path(args[3]);
            auto result = studio::timeCheck(J::parse(bytes(file)), file.parent_path(), job);
            studio::saveLag(result, fs::u8path(args[5]), job);
            std::cout << result.dump() << std::endl;
            return 0;
        }
        if (args[1] == "allan") {
            if (args.size() != 6 || args[2] != "--config" || args[4] != "--output")
                throw std::invalid_argument("allan --config INPUT.json --output NEW_DIR");
            std::signal(SIGINT, [](int) { job.cancel = true; });
            auto file = fs::u8path(args[3]);
            auto config = J::parse(bytes(file));
            J result;
            if (config.contains("profile")) {
                if (config.contains("channels") || config.contains("window"))
                    throw std::invalid_argument("select a profile or one static recording");
                result = studio::importNoise(config.at("profile"));
            } else {
                auto data = studio::analyzeChannels(config, file.parent_path(), job);
                if (data.streams.size() != 1)
                    throw std::invalid_argument("one static stream required");
                result = studio::noiseReport(data.streams[0], config.value("window", J::object()), job);
            }
            studio::saveNoise(result, fs::u8path(args[5]), job);
            std::cout << result.dump() << std::endl;
            return 0;
        }
        if (args[1] == "channels") {
            std::signal(SIGINT, [](int) { job.cancel = true; });
            if (args.size() != 6 || args[2] != "--config" || args[4] != "--output")
                throw std::invalid_argument("channels --config INPUT.json --output NEW_DIR");
            auto file = fs::u8path(args[3]);
            auto data = studio::analyzeChannels(J::parse(bytes(file)), file.parent_path(), job);
            studio::saveChannels(data, fs::u8path(args[5]), job);
            std::cout << data.report.dump() << std::endl;
            return 0;
        }
        if (args[1] == "rig-export") {
            if (args.size() != 13 || args[2] != "--input" || args[4] != "--bundle" ||
                args[6] != "--reference" || args[8] != "--cameras" || args[11] != "--output")
                throw std::invalid_argument("rig-export --input PREPARED --bundle BUNDLE --reference ID "
                                            "--cameras A B --output NEW_DIR");
            std::signal(SIGINT, [](int) { job.cancel = true; });
            auto rig = studio::readRig(fs::u8path(args[3]));
            auto result =
                studio::rigExport(studio::readBundle(fs::u8path(args[5]), rig), args[7], args[9], args[10]);
            studio::exportTransforms(result, fs::u8path(args[12]), job);
            std::cout << result.dump() << std::endl;
            return 0;
        }
        if (args[1] == "rig-check") {
            if ((args.size() != 11 && args.size() != 13) || args[2] != "--input" || args[4] != "--bundle" ||
                args[6] != "--cameras" || args[9] != "--output")
                throw std::invalid_argument("rig-check --input PREPARED --bundle BUNDLE --cameras A B "
                                            "--output NEW_DIR [--baseline-mm N]");
            double measured = 0;
            if (args.size() == 13) {
                size_t n;
                measured = std::stod(args[12], &n);
                if (args[11] != "--baseline-mm" || n != args[12].size() || !(measured > 0))
                    throw std::invalid_argument("expected positive measured baseline");
            }
            std::signal(SIGINT, [](int) { job.cancel = true; });
            auto root = fs::u8path(args[3]);
            auto rig = studio::readRig(root);
            auto bundle = studio::readBundle(fs::u8path(args[5]), rig);
            auto check = studio::checkRig(rig, bundle, args[7], args[8], measured, job);
            studio::saveChecks(check, rig, root, fs::u8path(args[10]), job);
            std::cout << check.report.dump() << std::endl;
            return 0;
        }
        if (args[1] == "rig-graph" || args[1] == "rig-bundle") {
            bool bundle = args[1] == "rig-bundle";
            fs::path dest, priors;
            if (args.size() < 6 || args[2] != "--input" || args[4] != "--reference")
                throw std::invalid_argument("rig-graph --input PREPARED --reference ID");
            bool review = false;
            studio::rig::Options options;
            for (size_t i = 6; i < args.size(); ++i) {
                if (args[i] == "--dataset-review" && !review)
                    review = true;
                else if (bundle && args[i] == "--output" && dest.empty() && i + 1 < args.size())
                    dest = fs::u8path(args[++i]);
                else if (bundle && args[i] == "--priors" && priors.empty() && i + 1 < args.size())
                    priors = fs::u8path(args[++i]);
                else if (args[i] == "--ignore" && i + 2 < args.size()) {
                    options.ignore.emplace(std::minmax(args[i + 1], args[i + 2]));
                    i += 2;
                } else if (args[i] == "--remove" && i + 1 < args.size()) {
                    auto &v = args[++i];
                    if (v.empty() || v.find_first_not_of("0123456789") != string::npos)
                        throw std::invalid_argument("invalid observation index");
                    options.remove.insert(std::stoull(v));
                } else
                    throw std::invalid_argument("invalid graph arguments");
            }
            std::signal(SIGINT, [](int) { job.cancel = true; });
            if (bundle) {
                if (dest.empty())
                    throw std::invalid_argument("rig-bundle requires --output");
                auto result = studio::solveRig(studio::readRig(fs::u8path(args[3])), args[5], review, options,
                                               priors.empty() ? J::object() : J::parse(bytes(priors)), job);
                studio::saveRig(result, dest, job);
                std::cout << J({{"pixels", result.at("pixels")},
                                {"rms_px", result.at("rms_px")},
                                {"rank_deficient", result.at("rank_deficient")},
                                {"status", result.at("status")}})
                                 .dump()
                          << std::endl;
                return 0;
            }
            auto graph =
                studio::initializeRig(studio::readRig(fs::u8path(args[3])), args[5], review, options, job);
            std::cout << graph.dump() << std::endl;
            return 0;
        }
        if (args[1] == "rig-pair") {
            bool review = args.size() == 7 && args[6] == "--dataset-review";
            bool compare = args.size() == 8 && args[6] == "--baseline-mm";
            if ((args.size() != 6 && !review && !compare) || args[2] != "--input" || args[4] != "--output")
                throw std::invalid_argument(
                    "rig-pair --input PREPARED --output NEW_DIR [--baseline-mm N | --dataset-review]");
            double baseline = 0;
            if (compare) {
                size_t n;
                baseline = std::stod(args[7], &n);
                if (n != args[7].size() || !(baseline > 0))
                    throw std::invalid_argument("expected positive measured baseline");
            }
            std::signal(SIGINT, [](int) { job.cancel = true; });
            auto pair = studio::solvePair(studio::readRig(fs::u8path(args[3])), review, baseline, job);
            studio::exportPair(pair, fs::u8path(args[5]), job);
            std::cout << pair.dump() << std::endl;
            return 0;
        }
        if (args[1] == "rig-groups") {
            std::signal(SIGINT, [](int) { job.cancel = true; });
            if (args.size() == 5 && args[2] == "--config" && args[4] == "--dry-run")
                std::cout << studio::buildGroups(J::parse(bytes(fs::u8path(args[3]))), job).dump()
                          << std::endl;
            else if ((args.size() == 6 || (args.size() == 8 && args[6] == "--reuse")) &&
                     args[2] == "--config" && args[4] == "--output")
                std::cout << studio::prepareRig(fs::u8path(args[3]), fs::u8path(args[5]),
                                                args.size() == 8 ? fs::u8path(args[7]) : fs::path{}, job)
                                 .dump()
                          << std::endl;
            else
                throw std::invalid_argument(
                    "rig-groups --config RIG.json (--dry-run | --output NEW_DIR [--reuse OLD_DIR])");
            return 0;
        }
        if (args[1] == "target") {
            if ((args.size() != 6 && args.size() != 8) || args[2] != "--config" || args[4] != "--output" ||
                (args.size() == 8 && args[6] != "--image"))
                throw std::invalid_argument("target --config TARGET.json --output NEW_DIR [--image PHOTO]");
            auto spec = studio::Target::parse(J::parse(bytes(fs::u8path(args[3]))));
            std::cout << studio::exportTarget(spec, fs::u8path(args[5]),
                                              args.size() == 8 ? fs::u8path(args[7]) : fs::path{})
                             .dump()
                      << std::endl;
            return 0;
        }
        if (args[1] == "transform") {
            if (args.size() != 4 || args[2] != "--config")
                throw std::invalid_argument("transform --config TRANSFORM.json");
            std::cout << studio::deriveTransforms(J::parse(bytes(fs::u8path(args[3])))).dump() << std::endl;
            return 0;
        }
        if (args[1] == "import") {
            if ((args.size() != 6 && args.size() != 7) || args[2] != "--config" || args[4] != "--project" ||
                (args.size() == 7 && args[6] != "--dry-run"))
                throw std::invalid_argument(
                    "import --config IMPORT.json --project NEW_DIR/project.json [--dry-run]");
            std::signal(SIGINT, [](int) { job.cancel = true; });
            std::cout << studio::importImages(fs::u8path(args[3]), fs::u8path(args[5]), args.size() == 7, job)
                             .dump()
                      << std::endl;
            return 0;
        }
        if (args[1] == "doctor") {
            if (args.size() > 3 || (args.size() == 3 && args[2] != "--json"))
                throw std::invalid_argument("doctor [--json]");
            std::cout << studio::capabilities().dump(args.size() == 3 ? -1 : 2) << std::endl;
            return 0;
        }
        if (args[1] == "inspect" || args[1] == "archive") {
            bool inspect = args[1] == "inspect";
            if ((args.size() != 6 && args.size() != (inspect ? 4 : 8)) || args[2] != "--project" ||
                (args.size() >= 6 && args[4] != "--output") || (args.size() == 8 && args[6] != "--reconnect"))
                throw std::invalid_argument("expected --project FILE and --output NEW_DIR");
            auto file = fs::u8path(args[3]);
            auto output = args.size() >= 6 ? fs::u8path(args[5]) : fs::path{};
            auto info =
                inspect ? studio::inspect(file)
                        : studio::archive(file, output, args.size() == 8 ? fs::u8path(args[7]) : fs::path{});
            if (inspect && args.size() == 6) {
                if (!fs::create_directories(output))
                    throw std::runtime_error("destination exists");
                writeFile(output / "inspection.json", info.dump(2));
            }
            std::cout << info.dump() << std::endl;
            return 0;
        }
        if (args[1] == "recover") {
            if (args.size() != 4 || args[2] != "--project")
                throw std::invalid_argument("recover --project PROJECT.json");
            code = 7;
            std::cout << studio::recoverRuns(fs::u8path(args[3])).dump() << std::endl;
            return 0;
        }
        if (args[1] == "migrate") {
            if (args.size() != 6 || args[2] != "--project" || args[4] != "--output")
                throw std::invalid_argument("migrate --project OLD.json --output NEW_DIR");
            std::cout << studio::migrate(fs::u8path(args[3]), fs::u8path(args[5])).dump() << std::endl;
            return 0;
        }
        std::map<string, string> a;
        for (size_t i = 2; i < args.size(); i++) {
            auto k = args[i];
            const std::set<string> monoKeys = {"--images",   "--config",      "--board",    "--square-mm",
                                               "--model",    "--output",      "--manifest", "--seed",
                                               "--no-cache", "--final-model", "--rectify",  "--save-project",
                                               "--project",  "--dry-run"};
            const std::set<string> rectifyKeys = {"--calibration", "--image", "--output",
                                                  "--hfov",        "--yaw",   "--pitch"};
            if (!(args[1] == "mono" ? monoKeys : rectifyKeys).count(k) || a.count(k))
                throw std::invalid_argument("unknown or repeated option: " + k);
            if (k == "--no-cache" || k == "--rectify" || k == "--save-project" || k == "--dry-run")
                a[k] = "1";
            else
                a[k] = args.at(++i);
        }
        if (args[1] == "mono" && a.count("--project")) {
            if (a.size() != 2 + a.count("--dry-run") || !a.count("--model"))
                throw std::invalid_argument("mono --project PROJECT.json --model ID|all [--dry-run]");
            auto path = fs::absolute(fs::u8path(a.at("--project")));
            auto input = studio::loadProjectInput(path, job);
            auto ids = a.at("--model") == "all" ? models : vector<string>{a.at("--model")};
            auto ready = studio::inspectMono(input, ids);
            ready["output"] = (path.parent_path() / "runs").generic_u8string();
            if (a.count("--dry-run")) {
                std::cout << ready.dump() << std::endl;
                return 0;
            }
            std::cout << ready.dump() << std::endl;
            studio::recoverRuns(path);
            std::signal(SIGINT, [](int) { job.cancel = true; });
            auto result = queuedSolve(input, ids, "", true);
            code = 7;
            auto receipt = studio::publishRun(path, input, result, studio::capabilities(), job);
            std::cout << receipt.dump() << std::endl;
            return receipt.at("state") == "failed" ? 4 : 0;
        }
        auto out = fs::u8path(a.at("--output"));
        if (fs::exists(out)) {
            code = 5;
            throw std::runtime_error("destination exists");
        }
        if (args[1] == "rectify") {
            code = 5;
            correct(J::parse(bytes(fs::u8path(a.at("--calibration")))), fs::u8path(a.at("--image")), out,
                    a.count("--hfov") ? stod(a["--hfov"]) : 90, a.count("--yaw") ? stod(a["--yaw"]) : 0,
                    a.count("--pitch") ? stod(a["--pitch"]) : 0);
            return 0;
        }
        if (args[1] != "mono")
            return 2;
        J cfg = J::object();
        if (a.count("--config"))
            cfg = J::parse(bytes(fs::u8path(a["--config"])));
        Request r;
        r.root = fs::absolute(fs::u8path(a.at("--images")));
        if (!fs::is_directory(r.root))
            throw std::invalid_argument("images directory");
        if (cfg.contains("board")) {
            auto &b = cfg["board"];
            if (b.at("type") != "checkerboard")
                throw std::invalid_argument("board type");
            r.board = {b.at("inner_cols"), b.at("inner_rows"), b.at("square_mm").get<double>() / 1000};
        }
        if (a.count("--board")) {
            std::istringstream s(a["--board"]);
            char c;
            if (!(s >> r.board.cols >> c >> r.board.rows) || c != 'x')
                throw std::invalid_argument("board CxR");
        }
        if (a.count("--square-mm"))
            r.board.step = stod(a["--square-mm"]) / 1000;
        else if (!cfg.contains("board"))
            throw std::invalid_argument("supply --square-mm");
        r.options = cfg.value("fit", J::object());
        if (!r.options.value("fix_skew", true) || r.options.value("loss", "huber") != "huber" ||
            r.options.value("auto_remove_outliers", false))
            throw std::invalid_argument(
                "only fixed skew and Huber supported; review outliers before removal");
        if (r.options.value("max_iterations", 100) < 1 || r.options.value("loss_scale_px", 1.5) <= 0)
            throw std::invalid_argument("invalid solver settings");
        r.options["seed"] = a.count("--seed") ? stoi(a["--seed"])
                                              : cfg.value("initialization", J::object()).value("seed", 723);
        r.options["rectify"] = bool(a.count("--rectify"));
        r.options["hfov_deg"] = cfg.value("rectification", J::object()).value("hfov_deg", 90.);
        if (cfg.contains("circle_radius"))
            r.options["circle_radius"] = cfg["circle_radius"];
        auto ids = cfg.value("models", models);
        if (a.count("--model"))
            ids = a["--model"] == "all" ? models : vector<string>{a["--model"]};
        for (auto &id : ids)
            if (std::find(models.begin(), models.end(), id) == models.end())
                throw std::invalid_argument("unknown model");
        auto final = a["--final-model"];
        if (ids.empty() ||
            (!final.empty() && final != "auto" && std::find(ids.begin(), ids.end(), final) == ids.end()))
            throw std::invalid_argument("model selection");
        job.progress = [](string s) { std::cerr << s << std::endl; };
        std::signal(SIGINT, [](int) { job.cancel = true; });
        cv::setRNGSeed(r.options["seed"]);
        detect(r, job, {}, !a.count("--no-cache"), fs::u8path(a["--manifest"]));
        if (cfg.contains("measurement_roi"))
            r.measurement = parseRegion(cfg.at("measurement_roi"), r.w, r.h);
        if (a.count("--dry-run")) {
            auto plan = studio::inspectMono(r, ids);
            plan["output"] = out.generic_u8string();
            std::cout << plan.dump() << std::endl;
            return 0;
        }
        for (auto &f : r.frames)
            std::cout << f.path << " " << f.split << " " << f.uv.size() << " " << f.reason << "\n";
        auto set = queuedSolve(r, ids, final, false);
        int n = 0;
        code = 5;
        publish(set, r, out, job, false, 90, 0, 0, a.count("--save-project") != 0);
        for (auto &[id, a] : set.runs) {
            if (a.ok()) {
                n++;
                std::cout << id << " " << a.doc["status"] << " RMS " << a.doc["fit"]["rms_px"] << " holdout "
                          << a.doc["holdout"]["rms_px"] << "\n";
            } else
                std::cout << a.doc << "\n";
        }
        return !n ? 3 : n == ids.size() ? 0 : 4;
    } catch (Cancelled &) {
        return 6;
    } catch (const std::exception &e) {
        std::cerr << e.what() << "\n";
        return code;
    }
}
#ifdef _WIN32
int wmain(int argc, wchar_t **argv) {
    vector<string> args;
    for (int i = 0; i < argc; i++)
        args.push_back(fs::path(argv[i]).u8string());
    return execute(args);
}
#else
int main(int argc, char **argv) {
    return execute({argv, argv + argc});
}
#endif
