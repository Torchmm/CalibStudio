#pragma once
#include "Samples.hpp"
#include "rig/TargetPose.hpp"
namespace rigtest {
inline string id(int i) {
    return "cam" + std::to_string(i);
}
inline Pose cameraFromRoot(int i) {
    return Pose({.01 * i, -.024 * i, .003 * i}, {-.065 * i, .001 * i, .002 * i});
}
// Known geometry used only by the mathematical tests. Each group shares a single physical pose.
struct Scene {
    J data = {{"association", "trigger"},
              {"target", {{"measured_feature_mm", 25}, {"kind", "aprilgrid"}}},
              {"groups", J::array()},
              {"observations", J::array()}};
    vector<Camera> cameras;
    explicit Scene(int count) {
        for (int i = 0; i < count; i++) {
            cameras.push_back(truth(i % 4));
            const auto &k = cameras.back();
            data["manifest"]["sensors"].push_back(id(i));
            data["profiles"][id(i)] = {
                {"model", models[k.m]}, {"parameters", k.params()}, {"image_size", {1280, 800}}};
        }
    }
    void add(vector<int> sensors, int n = 8, string split = "fit", double seedOffset = 0) {
        for (int j = 0; j < n; ++j) {
            int index = int(data["groups"].size());
            string key = std::to_string(index);
            Pose board({.35 * sin(index), .3 * cos(.6 * index), .1 * cos(.3 * index)},
                       {-.012 + .025 * cos(index), -.08, .89 + .025 * (index % 10)});
            J g = {{"group_id", key}, {"split", split}, {"eligible_for_fit", split == "fit"}};
            for (int i : sensors) {
                auto cam = cameraFromRoot(i);
                auto r = cam.rot() * board.rot();
                auto t = cam.rot() * board.t() + cam.t();
                V rot;
                cv::Rodrigues(r, rot);
                auto sample = studio::BoardFit{Pose(rot, t + V(seedOffset * i, 0, 0)), .2, 24}.document();
                J obs = {{"sensor_id", id(i)},
                         {"frame_id", id(i) + "-" + key},
                         {"usable_for_rig", true},
                         {"pose_frame", "T_camera_board"},
                         {"target_check", {{"usable_for_rig", true}}},
                         {"selected", 0},
                         {"candidates", J::array({sample})}};
                for (int k = 0; k < 24; k++) {
                    V x(.025 * (k % 6), .025 * (k / 6), 0);
                    P p;
                    if (!cameras[i].project(r * x + t, p))
                        throw std::logic_error("invalid fixture projection");
                    obs["points"].push_back({{"xyz_m", {x[0], x[1], 0}}, {"uv", {p.x, p.y}}, {"id", k}});
                }
                g["members"].push_back({{"sensor_id", id(i)}, {"index", data["observations"].size()}});
                data["observations"].push_back(std::move(obs));
            }
            data["groups"].push_back(std::move(g));
        }
    }
};
} // namespace rigtest
