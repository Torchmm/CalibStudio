#pragma once
#include "models/CameraModel.hpp"
using namespace mono;
inline fs::path fixtures(string id) {
    return fs::path("../../handoff/CalibStudio_Mono_Codex_v1.0/fixtures") / id;
}
inline vector<string> fields(string s) {
    std::istringstream in(s);
    vector<string> a;
    while (getline(in, s, ','))
        a.push_back(s);
    return a;
}
inline Camera truth(int m) {
    auto id = models.at(m);
    return camera(id, J::parse(std::ifstream(fixtures(id) / "truth.json"))["parameters"]);
}
