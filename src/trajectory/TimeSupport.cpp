#include "TimeSupport.hpp"
#include <cmath>
#include <limits>
#include <stdexcept>
namespace studio::trajectory {
std::vector<Interval> segments(const std::vector<Ns> &times, Ns maxGap) {
    if (maxGap <= 0)
        throw std::invalid_argument("invalid segment threshold");
    std::vector<Interval> out;
    for (Ns t : times) {
        if (!out.empty() && t <= out.back().last)
            throw std::invalid_argument("split restarts before building support");
        if (out.empty() || subtractNs(t, out.back().last) > maxGap)
            out.push_back({t, t});
        else
            out.back().last = t;
    }
    return out;
}
std::optional<Window> Grid::support(Ns t, Ns lo, Ns hi) const {
    if (step <= 0 || controls < 4 || lo > hi || step > std::numeric_limits<Ns>::max() / controls)
        throw std::invalid_argument("invalid spline grid or offset bounds");
    auto rel = subtractNs(t, start), a = addNs(rel, lo), b = addNs(rel, hi);
    if (a < 0 || b / step >= controls - 3)
        return {};
    int first = int(a / step);
    return Window{first, int(b / step) - first + 4, subtractNs(rel, step * first), step, lo, hi};
}
int Window::local(double shift) const {
    // Use the scalar part only to choose support. Keep full precision and derivatives in u().
    double ns = shift * 1.e9;
    if (!std::isfinite(ns) || ns < low - 1.e-5 || ns > high + 1.e-5)
        return -1;
    double x = (double(origin) + ns) / step;
    if (std::abs(x - std::round(x)) < 1.e-12)
        x = std::round(x);
    if (x < 0 || x >= count - 3)
        return -1;
    return int(std::floor(x));
}
} // namespace studio::trajectory
