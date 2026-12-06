#pragma once

#include "visiontrack/tracker.hpp"

#include <cstddef>
#include <fstream>
#include <optional>
#include <string>

namespace vt {
class CsvLogger {
public:
    explicit CsvLogger(const std::string& path);
    bool good() const;
    void write(std::size_t frame, double elapsedMs, double processMs, const std::optional<Pose>& pose);
    bool close();
private:
    std::ofstream file_;
};
}
