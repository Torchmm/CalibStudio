#pragma once
#include "time/ClockMap.hpp"
#include <vector>
namespace studio::trajectory {
struct Interval {
    Ns first, last;
    bool contains(Ns a, Ns b) const { return a >= first && a <= b && b <= last; }
};
std::vector<Interval> segments(const std::vector<Ns> &, Ns maxGap);
// 'first' identifies the first control in the union, not the first control at zero shift.
struct Window {
    int first, count;
    Ns origin, step, low, high;
    int local(double shift) const;
    double seconds() const { return step * 1.e-9; }
    template <class T> T u(const T &shift, int index) const {
        return (T((origin - index * step) * 1.e-9) + shift) / T(seconds());
    }
};
struct Grid {
    Ns start, step;
    int controls;
    std::optional<Window> support(Ns time, Ns minShift = 0, Ns maxShift = 0) const;
};
} // namespace studio::trajectory
