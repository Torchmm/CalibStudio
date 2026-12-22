#pragma once
#include "JointInitializer.hpp"
namespace studio::lvi {
struct ProjectionReview {
    J data;
    cv::Mat image, overlay;
    vector<V> points;
};
V projectMotion(const trajectory::Spline &, const Pose &il, const Pose &ic, V raw, Ns firing, Ns exposure,
                Ns dl, Ns dc);
trajectory::Spline restorePath(const J &);
const J &session(const J &, int index);
ProjectionReview project(const J &run, const J &options, const fs::path &base, Job &);
void writeProjection(const ProjectionReview &, const fs::path &, Job &);
} // namespace studio::lvi
