#include "visiontrack/logger.hpp"

#include <iomanip>
#include <locale>

namespace vt {
CsvLogger::CsvLogger(const std::string& path) : file_(path) {
    file_.imbue(std::locale::classic());
    if (file_) file_ << "frame,elapsed_ms,processing_ms,detected,t_x_m,t_y_m,t_z_m,distance_m\n";
}

bool CsvLogger::good() const {
    return file_.is_open() && static_cast<bool>(file_);
}

void CsvLogger::write(std::size_t frame, double elapsedMs, double processMs, const std::optional<Pose>& pose) {
    file_ << frame << ',' << std::fixed << std::setprecision(3) << elapsedMs << ',' << processMs << ',' << (pose ? 1 : 0);
    if (pose) {
        file_ << std::setprecision(6) << ',' << pose->tvec[0] << ',' << pose->tvec[1] << ',' << pose->tvec[2] << ',' << pose->distanceM();
    } else {
        file_ << ",,,,";
    }
    file_ << '\n';
}

bool CsvLogger::close() {
    file_.flush();
    const bool saved = good();
    file_.close();
    return saved && !file_.fail();
}
}
