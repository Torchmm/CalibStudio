#pragma once
#include "TimeSupport.hpp"
#include <ceres/jet.h>
#include <ceres/rotation.h>
#include <Eigen/Geometry>
#include <array>
#include <vector>
namespace studio::trajectory {
template <class T> using Vec = Eigen::Matrix<T, 3, 1>;
template <class T> using Quat = Eigen::Quaternion<T>;
using Vec3 = Vec<double>;
using Quatd = Quat<double>;
inline double scalar(double x) {
    return x;
}
template <class T, int N> double scalar(const ceres::Jet<T, N> &x) {
    return scalar(x.a);
}
template <class T> Vec<T> logSO3(const Quat<T> &q) {
    T a[] = {q.w(), q.x(), q.y(), q.z()};
    if (q.w() < T(0))
        for (auto &e : a)
            e = -e;
    Vec<T> v;
    ceres::QuaternionToAngleAxis(a, v.data());
    return v;
}
template <class T> Quat<T> expSO3(const Vec<T> &v) {
    T q[4];
    ceres::AngleAxisToQuaternion(v.data(), q);
    return {q[0], q[1], q[2], q[3]};
}
template <class T> struct State {
    Vec<T> p = Vec<T>::Zero(), v = Vec<T>::Zero(), a = Vec<T>::Zero(), omega = Vec<T>::Zero(),
           alpha = Vec<T>::Zero();
    Quat<T> q;
    Vec<T> specific(const Vec<T> &g) const { return q.conjugate() * (a - g); }
};
template <class T> struct Basis {
    std::array<T, 4> b, d, dd;
    Basis(T u, double step) {
        T v = T(1) - u, h = T(1. / step), hh = h * h;
        b = {v * v * v / T(6), (T(3) * u * u * u - T(6) * u * u + T(4)) / T(6),
             (T(1) + T(3) * u + T(3) * u * u - T(3) * u * u * u) / T(6), u * u * u / T(6)};
        d = {-v * v * h / T(2), (T(1.5) * u * u - T(2) * u) * h, (T(.5) + u - T(1.5) * u * u) * h,
             u * u * h / T(2)};
        dd = {v * hh, (T(3) * u - T(2)) * hh, (T(1) - T(3) * u) * hh, u * hh};
    }
};
template <class T>
State<T> evaluate(const std::array<Vec<T>, 4> &positions, const std::array<Quat<T>, 4> &rotations, T u,
                  double step) {
    Basis<T> basis(u, step);
    State<T> s;
    s.q = rotations.front();
    for (int i = 0; i < 4; ++i) {
        s.p += basis.b[i] * positions[i];
        s.v += basis.d[i] * positions[i];
        s.a += basis.dd[i] * positions[i];
    }
    for (int j = 1; j <= 3; ++j) {
        T b = T(0), d = T(0), dd = T(0);
        for (int i = j; i < 4; i++) {
            b += basis.b[i];
            d += basis.d[i];
            dd += basis.dd[i];
        }
        Vec<T> w = logSO3(rotations[j - 1].conjugate() * rotations[j]);
        auto inc = expSO3<T>(b * w);
        s.q = s.q * inc;
        // Transport previous body derivatives into the new local frame.
        Vec<T> transported = inc.conjugate() * s.omega;
        s.alpha = inc.conjugate() * s.alpha + transported.cross(d * w) + dd * w;
        s.omega = transported + d * w;
    }
    return s;
}
// Parameter ordering is [all xyzw rotations, all positions] over the full support union.
template <class T> bool sample(const Window &w, T const *const *x, T shift, State<T> &s) {
    int k = w.local(scalar(shift));
    if (k < 0)
        return false;
    std::array<Vec<T>, 4> p;
    std::array<Quat<T>, 4> q;
    for (int j = 0; j < 4; j++) {
        q[j] = Eigen::Map<const Quat<T>>(x[k + j]);
        p[j] = Eigen::Map<const Vec<T>>(x[w.count + k + j]);
    }
    s = evaluate(p, q, w.u(shift, k), w.seconds());
    return true;
}
struct Spline {
    Grid grid;
    std::vector<Vec3> p;
    std::vector<Quatd> q;
    explicit Spline(Grid);
    std::vector<double *> blocks(const Window &);
    std::optional<State<double>> at(Ns) const;
};
} // namespace studio::trajectory
