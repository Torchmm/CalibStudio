#pragma once
#include "eval/Metrics.hpp"
#include "imaging/Rectifier.hpp"
#include "target/Detect.hpp"
namespace mono {
struct Run {
    Seed seed;
    J doc, log;
    std::map<string, Eval> eval;
    bool ok() const {
        return doc.contains("parameters") && doc["parameters"] == seed.k.params() &&
               doc.at("model") == models.at(seed.k.m) && doc.at("solver_usable") == true &&
               doc.at("converged") == true;
    }
};
struct RunSet {
    string fingerprint, id, recommended, finalModel;
    std::map<string, Run> runs;
};
J checkedSplit(const Request &, const vector<string> &);
RunSet calibrate(const Request &, vector<string>, string, Job &, string source = "real_images");
void validateFinal(RunSet &, const Request &, string, Job &);
void publish(const RunSet &, const Request &, fs::path, Job &, bool images = false, double fov = 90,
             double yaw = 0, double pitch = 0, bool saveProject = false);
Camera loadCamera(const J &);
string uncertaintyHtml(const J &);
void correct(const J &, fs::path, fs::path, double = 90, double = 0, double = 0);
J projectData(const Request &, const RunSet &, fs::path);
bool restore(const J &, Request &, RunSet &, fs::path);
J boardJson(BoardSpec);
void writeFile(fs::path, string);
} // namespace mono
