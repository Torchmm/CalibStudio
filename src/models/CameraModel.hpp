#pragma once
#include "core/Types.hpp"
namespace mono {
inline const vector<string> models = {"pinhole_radtan", "opencv_fisheye", "double_sphere", "eucm"};
inline const vector<vector<string>> names = {{"fx", "fy", "cx", "cy", "k1", "k2", "p1", "p2", "k3"},
                                             {"fx", "fy", "cx", "cy", "k1", "k2", "k3", "k4"},
                                             {"fx", "fy", "cx", "cy", "xi", "alpha"},
                                             {"fx", "fy", "cx", "cy", "alpha", "beta"}};
template <class T> bool proj(int m, const T *c, const T *v, T *u) {
    using std::atan2;
    using std::isfinite;
    using std::sqrt;
    T x = v[0], y = v[1], z = v[2], s = x * x + y * y, l = s + z * z;
    if (!(l > 1e-24 && c[0] > 0 && c[1] > 0))
        return false;
    if (m < 2 && z <= 1e-12)
        return false;
    if (m == 0) {
        x /= z;
        y /= z;
        s = x * x + y * y;
        T r = 1. + s * (c[4] + s * (c[5] + s * c[8]));
        T a = x * r + 2. * c[6] * x * y + c[7] * (s + 2. * x * x);
        y = y * r + c[6] * (s + 2. * y * y) + 2. * c[7] * x * y;
        x = a;
    } else if (m == 1) {
        T r = 1. / z;
        if (s > 1e-20 * z * z) {
            T h = sqrt(s), t = atan2(h, z), q = t * t;
            r = t / h * (1. + q * (c[4] + q * (c[5] + q * (c[6] + q * c[7]))));
        }
        x *= r;
        y *= r;
    } else {
        T a = c[m == 2 ? 5 : 4];
        if (a < 0 || a > 1)
            return false;
        T w = a <= .5 ? a / (1. - a) : (1. - a) / a, h;
        if (m == 2) {
            T b = c[4], d = sqrt(l);
            if (b <= -1 || b >= 1 || z <= -(w + b) * d / sqrt(1. + 2. * w * b + b * b))
                return false;
            T p = b * d + z;
            h = a * sqrt(s + p * p) + (1. - a) * p;
        } else {
            if (c[5] <= 0)
                return false;
            T d = sqrt(c[5] * s + z * z);
            if (z <= -w * d)
                return false;
            h = a * d + (1. - a) * z;
        }
        if (h <= 1e-12)
            return false;
        x /= h;
        y /= h;
    }
    u[0] = c[0] * x + c[2];
    u[1] = c[1] * y + c[3];
    return isfinite(u[0]) && isfinite(u[1]);
}
struct Camera {
    int m = 0;
    std::array<double, 9> a{};
    int count() const { return int(names.at(m).size()); }
    cv::Matx33d K() const { return {a[0], 0, a[2], 0, a[1], a[3], 0, 0, 1}; }
    vector<double> D() const {
        if (m > 1)
            throw std::invalid_argument("no OpenCV D");
        return {a.begin() + 4, a.begin() + count()};
    }
    J params() const {
        J j;
        for (int i = 0; i < count(); i++)
            j[names[m][i]] = a[i];
        return j;
    }
    bool project(V v, P &p) const {
        double b[2];
        if (!proj(m, a.data(), v.val, b))
            return false;
        p = {b[0], b[1]};
        return true;
    }
    bool ray(P, V &) const;
    double limit() const;
};
Camera camera(string, const J &);
} // namespace mono
