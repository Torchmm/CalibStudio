#pragma once
#include "ViState.hpp"
namespace studio::vi {
// World is anchored to the printed board. One acquisition time for all points of a global exposure.
struct CameraSplineFactor {
    Window window;
    mono::Camera k;
    struct Point {
        Vec3 x;
        double u, v;
    };
    std::vector<Point> points;
    double sigma;
    Quatd rc = Quatd::Identity();
    Vec3 offset = Vec3::Zero();
    template <class T> bool operator()(T const *const *x, T *out) const {
        int n = 2 * window.count;
        State<T> state;
        if (!sample(window, x, x[n + 2][0], state))
            return false;
        Quat<T> ic = Eigen::Map<const Quat<T>>(x[n]);
        Vec<T> t = Eigen::Map<const Vec<T>>(x[n + 1]);
        t += ic * offset.template cast<T>();
        Quat<T> cw = (state.q * ic * rc.template cast<T>()).conjugate();
        Vec<T> origin = state.p + state.q * t;
        T c[9];
        for (int i = 0; i < 9; ++i)
            c[i] = T(k.a[i]);
        for (auto &p : points) {
            Vec<T> v = cw * (p.x.template cast<T>() - origin);
            T u[2];
            if (!mono::proj(k.m, c, v.data(), u))
                return false;
            *out++ = (T(p.u) - u[0]) / T(sigma);
            *out++ = (T(p.v) - u[1]) / T(sigma);
        }
        return true;
    }
};
} // namespace studio::vi
