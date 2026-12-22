#include "RigConstraints.hpp"
namespace studio::rig {
namespace {
struct Prior {
    int index;
    double value, sigma;
    template <class T> bool operator()(const T *intrinsics, T *out) const {
        out[0] = (intrinsics[index] - T(value)) / T(sigma);
        return true;
    }
};
} // namespace
void Variables::configure(ceres::Problem &problem, Dataset &data, const string &ref, const J &priors) {
    require(priors.is_object(), "intrinsic priors must be an object");
    for (auto &[sensor, fields] : priors.items())
        require(data.cameras.count(sensor) && fields.is_object() && !fields.empty(),
                "unknown camera or empty prior");
    for (auto &[sensor, k] : data.cameras) {
        if (sensor != ref) {
            poseOffset[sensor] = int(columns.size());
            for (auto axis : {"rx", "ry", "rz", "tx", "ty", "tz"})
                columns.push_back({sensor + "." + axis, .01});
        }
        auto a = k.a.data();
        problem.AddParameterBlock(a, 9);
        if (!priors.contains(sensor)) {
            problem.SetParameterBlockConstant(a);
            continue;
        }
        for (auto &[name, prior] : priors.at(sensor).items()) {
            auto &fields = names.at(k.m);
            auto it = std::find(fields.begin(), fields.end(), name);
            require(it != fields.end() && prior.is_object() && !prior.value("source", "").empty(),
                    "expected known intrinsic with independent prior source");
            int i = int(it - fields.begin());
            double sigma = prior.at("sigma");
            require(std::isfinite(sigma) && sigma > 0, "expected positive prior standard deviation");
            intrinsics[sensor][i] = int(columns.size());
            columns.push_back({sensor + "." + name, i < 4 ? 1. : .01, sigma});
            auto cost = new ceres::AutoDiffCostFunction<Prior, 1, 9>(new Prior{i, a[i], sigma});
            problem.AddResidualBlock(cost, nullptr, a);
            if (i < 2)
                problem.SetParameterLowerBound(a, i, 1e-6);
            if (name == "alpha" || name == "xi") {
                problem.SetParameterLowerBound(a, i, name == "xi" ? -.999999 : 0.);
                problem.SetParameterUpperBound(a, i, name == "xi" ? .999999 : 1.);
            }
            if (name == "beta")
                problem.SetParameterLowerBound(a, i, 1e-6);
        }
        vector<int> locked;
        for (int i = 0; i < 9; ++i)
            if (!intrinsics[sensor].count(i))
                locked.push_back(i);
        if (!locked.empty())
            problem.SetManifold(a, new ceres::SubsetManifold(9, locked));
    }
}
J Variables::information(const cv::Mat &reduced, bool priors) const {
    cv::Mat h = reduced.clone();
    J labels = J::array(), scales = J::array(), spectrum = J::array(), weakest = J::array();
    for (int i = 0; i < h.rows; i++) {
        auto &c = columns[i];
        labels.push_back(c.label);
        scales.push_back(c.scale);
        if (priors && c.sigma > 0)
            h.at<double>(i, i) += 1 / (c.sigma * c.sigma);
        for (int j = 0; j < h.cols; j++)
            h.at<double>(i, j) *= c.scale * columns[j].scale;
    }
    cv::Mat values, vectors;
    require(cv::checkRange(h) && cv::eigen(h, values, vectors), "invalid information matrix");
    double cutoff = std::max(1e-12, values.at<double>(0) * 1e-10);
    int rank = 0;
    for (int i = 0; i < h.rows; i++) {
        double value = values.at<double>(i);
        spectrum.push_back(value);
        rank += value > cutoff;
        weakest.push_back(vectors.at<double>(h.rows - 1, i));
    }
    return {{"dimension", h.rows},
            {"rank", rank},
            {"threshold", cutoff},
            {"spectrum", spectrum},
            {"order", labels},
            {"scales", scales},
            {"weakest", weakest},
            {"includes_priors", priors},
            {"parameterization", "camera_from_reference_angle_axis_rad_translation_m"}};
}
} // namespace studio::rig
