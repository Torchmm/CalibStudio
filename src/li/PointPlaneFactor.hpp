#pragma once
#include "trajectory/ImuFactors.hpp"
namespace studio::li {
using namespace trajectory;
// Fixed world surfel for one inner solve. Re-evaluate the original laser return at
// its firing time. No pre-corrected coordinates enter the residual.
struct PointPlaneFactor {
    Window window;
    Vec3 raw, center, normal;
    double sigma;
    bool shared = false;
    template <class T> bool operator()(T const *const *x, T *out) const {
        int n = 2 * window.count;
        State<T> state;
        if (!sample(window, x, x[n + 2][0], state))
            return false;
        Quat<T> il = Eigen::Map<const Quat<T>>(x[n]);
        Vec<T> t = Eigen::Map<const Vec<T>>(x[n + 1]);
        Vec<T> p = state.p + state.q * (il * raw.template cast<T>() + t);
        if (shared) {
            Eigen::Map<const Vec<T>> v(x[n + 3]);
            out[0] = (v.dot(p) - x[n + 4][0]) / T(sigma);
        } else
            out[0] = normal.template cast<T>().dot(p - center.template cast<T>()) / T(sigma);
        return true;
    }
};
} // namespace studio::li
