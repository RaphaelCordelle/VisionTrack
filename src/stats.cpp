#include "visiontrack/stats.hpp"

#include <algorithm>
#include <cmath>

namespace vt {
bool RunningStats::add(double x) {
    if (!std::isfinite(x)) return false;
    ++count_;
    if (count_ == 1) {
        mean_ = min_ = max_ = x;
        m2_ = 0.0;
        return true;
    }
    min_ = std::min(min_, x);
    max_ = std::max(max_, x);
    const double delta = x - mean_;
    mean_ += delta / static_cast<double>(count_);
    const double delta2 = x - mean_;
    m2_ += delta * delta2;
    return true;
}
StatsSummary RunningStats::summary() const {
    if (count_ == 0) return {};
    return {count_, mean_, min_, max_, count_ > 1 ? std::sqrt(m2_ / static_cast<double>(count_ - 1)) : 0.0};
}
}
