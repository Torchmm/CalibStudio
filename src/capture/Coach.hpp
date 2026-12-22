#pragma once
#include "Recorder.hpp"
#include "target/TargetRegistry.hpp"
namespace studio::capture {
class Coach {
    struct Observation {
        int segment;
        Ns time;
    };
    struct History {
        J spec;
        bool deviceTime = true;
        std::set<int> selected, manual, cells;
        vector<std::array<double, 7>> views;
        vector<Observation> seen;
        V low{}, high{};
        double peak = 0;
        int images = 0, scans = 0, axes = 0, gaps = 0, detected = 0, still = 0;
        double rich = 0;
    };
    std::map<string, History> data;
    std::optional<Target> board;
    bool automatic, kalibr;

  public:
    explicit Coach(const J &);
    void image(const string &, int index, int segment, Ns, const cv::Mat &, bool select, bool deviceTime);
    void mark(const string &, int index);
    void inertial(const string &, V gyro);
    void geometry(const string &, const vector<V> &);
    void gap(const string &);
    J summary() const;
};
J materialize(const fs::path &, const fs::path &, Job &);
J readDataset(const fs::path &, Job &);
} // namespace studio::capture
