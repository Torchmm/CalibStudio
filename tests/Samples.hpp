#pragma once
#include "Fixtures.hpp"
#include "solve/Solver.hpp"
inline Request samples(int m, bool noisy = false) {
    Request r;
    r.w = 1280;
    r.h = 800;
    std::ifstream f(fixtures(models[m]) / "observations.csv");
    string line;
    getline(f, line);
    while (getline(f, line)) {
        auto a = fields(line);
        if (a[2] == "0") {
            auto &v = r.frames.emplace_back();
            v.id = v.group = a[0];
            v.split = a[1];
        }
        r.frames.back().uv.emplace_back(stod(a[noisy ? 5 : 3]), stod(a[noisy ? 6 : 4]));
    }
    return r;
}
