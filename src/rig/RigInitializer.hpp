#pragma once
#include "RigGeometry.hpp"
namespace studio {
namespace rig {
using Pair = std::pair<string, string>;
struct Options {
    std::set<Pair> ignore;
    std::set<size_t> remove;
};
struct Capture {
    string id;
    std::map<string, Observation> views;
};
struct Dataset {
    std::map<string, Camera> cameras;
    vector<Capture> fit, held;
    size_t removed = 0;
    J excluded = J::array();
};
Dataset collect(const J &, bool, const Options &, Job &);
J edges(const Dataset &, const Options &, Job &);
J initialize(const Dataset &, const string &, const Options &, Job &);
} // namespace rig
mono::J initializeRig(const mono::J &, const mono::string &, bool, const rig::Options &, mono::Job &);
} // namespace studio
