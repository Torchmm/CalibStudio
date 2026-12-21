#pragma once
#include "solve/Bundle.hpp"
namespace mono {
struct Error {
    string id;
    int corner, fold;
    P obs, pred;
    bool valid;
    double radius;
};
struct Eval {
    vector<Error> points;
    std::map<std::pair<string, int>, Pose> poses;
    J summary;
};
J stats(vector<double>);
cv::Rect parseRegion(const J &, int width, int height);
J regionBounds(cv::Rect);
J regionStats(const Request &, const std::map<string, Eval> &);
J coverage(const Request &);
double radius(const Request &, P);
Eval evaluate(const Seed &, const Request &, string, Job &);
J stability(const Seed &, const Request &, Job &);
} // namespace mono
