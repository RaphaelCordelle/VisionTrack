#pragma once

#include <opencv2/core.hpp>
#include <opencv2/objdetect/aruco_detector.hpp>

#include <optional>
#include <string>
#include <vector>

namespace vt {
struct Calibration {
    cv::Mat cameraMatrix;
    cv::Mat distortion;
    cv::Size imageSize;
    double rmsPx = 0.0;
};
struct Pose {
    cv::Vec3d rvec;
    cv::Vec3d tvec;
    double depthM() const { return tvec[2]; }
    double distanceM() const { return cv::norm(tvec); }
};

bool validMarkerSizeMm(double value);
std::vector<cv::Point3f> markerObjectPoints(double sideMeters);
std::optional<Calibration> loadCalibration(const std::string& path);
void saveCalibration(const std::string& path, const Calibration& calibration);

class MarkerTracker {
public:
    MarkerTracker(const Calibration& calibration, double markerSideMeters, int targetId = 7);
    std::optional<Pose> detect(const cv::Mat& frame, cv::Mat& annotated);
private:
    cv::aruco::ArucoDetector detector_;
    cv::Mat cameraMatrix_;
    cv::Mat distortion_;
    cv::Size imageSize_;
    std::vector<cv::Point3f> objectPoints_;
    int targetId_;
};
}
