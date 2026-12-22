#pragma once
#include "vi/ViState.hpp"
namespace studio::lvi {
using namespace trajectory;
struct TrackFactor {
    Window window;
    mono::Camera k;
    double u, v, sigma;
    template <class T> bool operator()(T const *const *x, T *out) const {
        int n = 2 * window.count;
        State<T> s;
        if (!sample(window, x, x[n + 2][0], s))
            return false;
        Quat<T> ic = Eigen::Map<const Quat<T>>(x[n]);
        Vec<T> lever = Eigen::Map<const Vec<T>>(x[n + 1]), world = Eigen::Map<const Vec<T>>(x[n + 3]);
        Vec<T> point = ic.conjugate() * (s.q.conjugate() * (world - s.p) - lever);
        T c[9], px[2];
        for (int j = 0; j < 9; j++)
            c[j] = T(k.a[j]);
        if (!mono::proj(k.m, c, point.data(), px))
            return false;
        out[0] = (T(u) - px[0]) / T(sigma);
        out[1] = (T(v) - px[1]) / T(sigma);
        return true;
    }
};
} // namespace studio::lvi
