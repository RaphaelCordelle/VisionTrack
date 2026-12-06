#pragma once

#include <cstddef>

namespace vt {
struct StatsSummary {
    std::size_t count = 0;
    double mean = 0.0;
    double min = 0.0;
    double max = 0.0;
    double sampleStdDev = 0.0;
};

class RunningStats {
public:
    bool add(double x);
    StatsSummary summary() const;
private:
    std::size_t count_ = 0;
    double mean_ = 0.0;
    double m2_ = 0.0;
    double min_ = 0.0;
    double max_ = 0.0;
};

}
