#include "visiontrack/tracker.hpp"

#include <opencv2/geometry/3d.hpp>
#include <opencv2/imgproc.hpp>

#include <cmath>
#include <filesystem>
#include <stdexcept>

namespace vt {
namespace {
bool validCalibration(const Calibration& calibration) {
    if (calibration.cameraMatrix.rows != 3 || calibration.cameraMatrix.cols != 3 || calibration.cameraMatrix.channels() != 1) return false;
    if (calibration.cameraMatrix.depth() != CV_32F && calibration.cameraMatrix.depth() != CV_64F) return false;
    if (calibration.distortion.empty() || calibration.distortion.channels() != 1) return false;
    if (calibration.distortion.depth() != CV_32F && calibration.distortion.depth() != CV_64F) return false;
    if (calibration.distortion.rows != 1 && calibration.distortion.cols != 1) return false;
    const auto count = calibration.distortion.total();
    if (count != 4 && count != 5 && count != 8 && count != 12 && count != 14) return false;
    if (calibration.imageSize.width <= 0 || calibration.imageSize.height <= 0 || !std::isfinite(calibration.rmsPx) || calibration.rmsPx < 0.0) return false;
    if (!cv::checkRange(calibration.cameraMatrix) || !cv::checkRange(calibration.distortion)) return false;
    cv::Mat cameraMatrix;
    calibration.cameraMatrix.convertTo(cameraMatrix, CV_64F);
    const bool focal = cameraMatrix.at<double>(0, 0) > 0.0 && cameraMatrix.at<double>(1, 1) > 0.0;
    const bool bottom = std::abs(cameraMatrix.at<double>(2, 0)) < 1e-9 && std::abs(cameraMatrix.at<double>(2, 1)) < 1e-9 && std::abs(cameraMatrix.at<double>(2, 2) - 1.0) < 1e-9;
    return focal && bottom;
}
}

bool validMarkerSizeMm(double value) {
    return std::isfinite(value) && value > 0.0 && value <= 1000.0;
}

std::vector<cv::Point3f> markerObjectPoints(double sideMeters) {
    if (!validMarkerSizeMm(sideMeters * 1000.0)) throw std::invalid_argument("Taille du marqueur invalide");
    const float h = static_cast<float>(sideMeters / 2.0);
    // Ordre des coins impose par IPPE_SQUARE.
    return {{-h, h, 0.0f}, {h, h, 0.0f}, {h, -h, 0.0f}, {-h, -h, 0.0f}};
}

std::optional<Calibration> loadCalibration(const std::string& path) {
    try {
        if (!std::filesystem::is_regular_file(path)) return std::nullopt;
        cv::FileStorage file(path, cv::FileStorage::READ);
        if (!file.isOpened()) return std::nullopt;
        if (file["camera_matrix"].empty() || file["distortion_coefficients"].empty()) return std::nullopt;
        if (file["image_width"].empty() || file["image_height"].empty() || file["rms_px"].empty()) return std::nullopt;
        Calibration calibration;
        file["camera_matrix"] >> calibration.cameraMatrix;
        file["distortion_coefficients"] >> calibration.distortion;
        file["image_width"] >> calibration.imageSize.width;
        file["image_height"] >> calibration.imageSize.height;
        file["rms_px"] >> calibration.rmsPx;
        if (!validCalibration(calibration)) return std::nullopt;
        calibration.cameraMatrix.convertTo(calibration.cameraMatrix, CV_64F);
        calibration.distortion.convertTo(calibration.distortion, CV_64F);
        return calibration;
    } catch (const cv::Exception&) {
        return std::nullopt;
    } catch (const std::filesystem::filesystem_error&) {
        return std::nullopt;
    }
}

void saveCalibration(const std::string& path, const Calibration& calibration) {
    if (!validCalibration(calibration)) {
        throw std::invalid_argument("Calibration invalide : fichier existant conserve");
    }
    if (std::filesystem::exists(path)) {
        std::filesystem::copy_file(path, path + ".bak", std::filesystem::copy_options::overwrite_existing);
    }
    cv::FileStorage file(path, cv::FileStorage::WRITE);
    if (!file.isOpened()) throw std::runtime_error("Impossible d'ecrire la calibration : " + path);
    file << "camera_matrix" << calibration.cameraMatrix;
    file << "distortion_coefficients" << calibration.distortion;
    file << "image_width" << calibration.imageSize.width;
    file << "image_height" << calibration.imageSize.height;
    file << "rms_px" << calibration.rmsPx;
    file.release();
    if (!loadCalibration(path)) throw std::runtime_error("Calibration enregistree invalide : " + path);
}

MarkerTracker::MarkerTracker(const Calibration& calibration, double markerSideMeters, int targetId)
    : detector_(cv::aruco::getPredefinedDictionary(cv::aruco::DICT_4X4_50)),
      cameraMatrix_(calibration.cameraMatrix.clone()),
      distortion_(calibration.distortion.clone()),
      imageSize_(calibration.imageSize),
      objectPoints_(markerObjectPoints(markerSideMeters)),
      targetId_(targetId) {
    if (!validCalibration(calibration)) throw std::invalid_argument("Calibration invalide");
    if (targetId < 0 || targetId >= 50) throw std::invalid_argument("ID hors du dictionnaire 4X4_50");
}

std::optional<Pose> MarkerTracker::detect(const cv::Mat& frame, cv::Mat& annotated) {
    if (frame.empty()) {
        annotated.release();
        return std::nullopt;
    }
    if (frame.size() != imageSize_) throw std::invalid_argument("Resolution differente de la calibration");
    annotated = frame.clone();
    std::vector<int> ids;
    std::vector<std::vector<cv::Point2f>> corners;
    detector_.detectMarkers(frame, corners, ids);
    if (!ids.empty()) cv::aruco::drawDetectedMarkers(annotated, corners, ids);
    for (std::size_t i = 0; i < ids.size(); ++i) {
        if (ids[i] != targetId_) continue;
        cv::Vec3d rvec, tvec;
        const bool solved = cv::solvePnP(objectPoints_, corners[i], cameraMatrix_, distortion_, rvec, tvec, false, cv::SOLVEPNP_IPPE_SQUARE);
        if (!solved) return std::nullopt;
        bool finite = true;
        for (int j = 0; j < 3; ++j) finite = finite && std::isfinite(rvec[j]) && std::isfinite(tvec[j]);
        if (!finite || tvec[2] <= 0.0) return std::nullopt;
        cv::drawFrameAxes(annotated, cameraMatrix_, distortion_, rvec, tvec, static_cast<float>(objectPoints_[1].x));
        return Pose{rvec, tvec};
    }
    return std::nullopt;
}
}
