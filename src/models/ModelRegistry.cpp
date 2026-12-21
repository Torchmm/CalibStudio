#include "CameraModel.hpp"
namespace mono {
Camera camera(string id, const J &j) {
    Camera k;
    k.m = int(std::find(models.begin(), models.end(), id) - models.begin());
    for (int i = 0; i < k.count(); i++) {
        k.a[i] = j.at(names[k.m][i]);
        if (!std::isfinite(k.a[i]))
            throw std::invalid_argument("nonfinite");
    }
    P p;
    if (!k.project({0, 0, 1}, p))
        throw std::invalid_argument("invalid camera");
    return k;
}
double Camera::limit() const {
    for (int i = 1; i <= 512; i++) {
        double t = i * CV_PI / 1024, q = t * t;
        if (1 + q * (3 * a[4] + q * (5 * a[5] + q * (7 * a[6] + 9 * q * a[7]))) <= 0)
            return (i - 1) * CV_PI / 1024;
    }
    return CV_PI / 2;
}
bool Camera::ray(P p, V &v) const {
    double x = (p.x - a[2]) / a[0], y = (p.y - a[3]) / a[1], s = x * x + y * y;
    if (!std::isfinite(s) || s > 1e12)
        return false;
    v = {x, y, 1};
    if (m == 0) {
        for (int i = 0; i < 30; i++) {
            P u, r, t;
            if (!project(v, u) || !project(v + V(1e-7, 0, 0), r) || !project(v + V(0, 1e-7, 0), t))
                return false;
            r = (r - u) * 1e7;
            t = (t - u) * 1e7;
            double det = r.cross(t);
            if (det <= 0 || r.x <= 0 || t.y <= 0)
                return false;
            P e = p - u;
            if (norm(e) < 1e-9)
                break;
            v += V(e.cross(t) / det, r.cross(e) / det, 0);
        }
    } else if (m == 1 && s > 0) {
        double lo = 0, hi = limit(), r = sqrt(s);
        for (int i = 0; i < 55; i++) {
            double t = (lo + hi) * .5, q = t * t;
            if (t * (1 + q * (a[4] + q * (a[5] + q * (a[6] + q * a[7])))) < r)
                lo = t;
            else
                hi = t;
        }
        v = {x * sin(lo) / r, y * sin(lo) / r, cos(lo)};
    } else if (m >= 2) {
        double A = a[m == 2 ? 5 : 4], B = m == 2 ? 1 : a[5], d = 1 - (2 * A - 1) * B * s;
        if (d <= 0)
            return false;
        double z = (1 - B * A * A * s) / (A * sqrt(d) + 1 - A);
        if (m == 2) {
            double b = a[4], q = z * z + (1 - b * b) * s;
            if (q <= 0)
                return false;
            double k = (z * b + sqrt(q)) / (z * z + s);
            v = {k * x, k * y, k * z - b};
        } else
            v = {x, y, z};
    }
    v = cv::normalize(v);
    P q;
    return project(v, q) && norm(q - p) < 1e-5;
}
} // namespace mono
