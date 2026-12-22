#pragma once
#include "Spline.hpp"
#include <ceres/ceres.h>
namespace studio::trajectory {
struct Noise {
    Vec3 density, walk;
    Vec3 sigma(double dt, bool randomWalk = false) const;
};
struct BiasWalk {
    Vec3 sigma;
    template <class T> bool operator()(const T *a, const T *b, T *out) const {
        for (int i = 0; i < 3; ++i)
            out[i] = (b[i] - a[i]) / T(sigma[i]);
        return true;
    }
};
struct Penalty {
    double huber = 0, reject = 0;
    ceres::LossFunction *loss() const;
    bool accept(double squaredZ) const;
};
struct Score {
    int blocks = 0, rejected = 0;
    double physical2 = 0, white2 = 0, cost = 0;
    void record(const Vec3 &, const Vec3 &sigma, Penalty);
};
struct Bias {
    Ns first, step;
    std::vector<Vec3> nodes;
    Bias(Ns first, Ns last, Ns step, Vec3 constant = Vec3::Zero());
    int index(Ns) const;
    double fraction(Ns, int i) const;
    void connect(ceres::Problem &, Noise, Penalty = {});
};
// x = eight trajectory blocks, current and next bias, then gravity for specific force.
struct ImuFactor {
    Window w;
    Vec3 measurement, sigma;
    double fraction;
    bool acceleration;
    template <class T> bool operator()(T const *const *x, T *out) const {
        State<T> state;
        if (!sample(w, x, T(0), state))
            return false;
        Vec<T> predicted = acceleration ? state.specific(Eigen::Map<const Vec<T>>(x[10])) : state.omega;
        for (int k = 0; k < 3; k++) {
            T bias = T(1 - fraction) * x[8][k] + T(fraction) * x[9][k];
            out[k] = (T(measurement[k]) - predicted[k] - bias) / T(sigma[k]);
        }
        return true;
    }
    ceres::ResidualBlockId add(ceres::Problem &, Spline &, Bias &, Ns, Vec3 *gravity, Penalty) const;
};
void registerSpline(ceres::Problem &, Spline &);
void registerGravity(ceres::Problem &, Vec3 &);
std::string termination(const ceres::Solver::Summary &, size_t before, size_t after, bool boundary);
} // namespace studio::trajectory
