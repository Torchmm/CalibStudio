#include "core/CalibrationService.hpp"
#include <csignal>
using namespace mono;
static Job job;
static int execute(vector<string> args) {
    if (args.size() < 2 || args[1] == "--help") {
        std::cout << "calib_cli mono --images DIR [--config JSON] --board 9x6 --square-mm 30 --model "
                     "all|pinhole_radtan|opencv_fisheye|double_sphere|eucm --output NEW_DIR [--manifest CSV] "
                     "[--seed N] [--no-cache] [--final-model auto|ID] [--rectify]\n"
                     "Config: optional measurement_roi [x,y,width,height] in raw pixels (diagnostic "
                     "only)\ncalib_cli rectify "
                     "--calibration JSON --image FILE --output NEW.png [--hfov 90 --yaw 0 --pitch 0]\n";
        return args.size() < 2 ? 2 : 0;
    }
    int code = 2;
    try {
        std::map<string, string> a;
        for (size_t i = 2; i < args.size(); i++) {
            auto k = args[i];
            const std::set<string> monoKeys = {"--images",   "--config",      "--board",    "--square-mm",
                                               "--model",    "--output",      "--manifest", "--seed",
                                               "--no-cache", "--final-model", "--rectify"};
            const std::set<string> rectifyKeys = {"--calibration", "--image", "--output",
                                                  "--hfov",        "--yaw",   "--pitch"};
            if (!(args[1] == "mono" ? monoKeys : rectifyKeys).count(k) || a.count(k))
                throw std::invalid_argument("unknown or repeated option: " + k);
            if (k == "--no-cache" || k == "--rectify")
                a[k] = "1";
            else
                a[k] = args.at(++i);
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
        for (auto &f : r.frames)
            std::cout << f.path << " " << f.split << " " << f.uv.size() << " " << f.reason << "\n";
        auto set = calibrate(r, ids, final, job);
        int n = 0;
        code = 5;
        publish(set, r, out, job);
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
