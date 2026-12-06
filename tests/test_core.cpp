#include "visiontrack/logger.hpp"
#include "visiontrack/stats.hpp"
#include "visiontrack/tracker.hpp"

#include <opencv2/geometry/2d.hpp>
#include <opencv2/geometry/3d.hpp>
#include <opencv2/imgproc.hpp>

#include <algorithm>
#include <cmath>
#include <filesystem>
#include <fstream>
#include <functional>
#include <iostream>
#include <limits>
#include <stdexcept>
#include <string>
#include <utility>
#include <vector>

void require(bool condition, const std::string& message) {
    if (!condition) throw std::runtime_error(message);
}

bool near(double actual, double expected, double tolerance = 1e-6) {
    return std::abs(actual - expected) < tolerance;
}

vt::Calibration testCalibration() {
    vt::Calibration c;
    c.cameraMatrix = cv::Mat::eye(3, 3, CV_64F);
    c.cameraMatrix.at<double>(0, 0) = 800;
    c.cameraMatrix.at<double>(1, 1) = 800;
    c.cameraMatrix.at<double>(0, 2) = 320;
    c.cameraMatrix.at<double>(1, 2) = 240;
    c.distortion = cv::Mat::zeros(1, 5, CV_64F);
    c.imageSize = cv::Size(640, 480);
    c.rmsPx = 0.5;
    return c;
}

void writeCalibrationFixture(const std::string& path, const vt::Calibration& c, bool includeRms = true) {
    cv::FileStorage file(path, cv::FileStorage::WRITE);
    file << "camera_matrix" << c.cameraMatrix;
    file << "distortion_coefficients" << c.distortion;
    file << "image_width" << c.imageSize.width;
    file << "image_height" << c.imageSize.height;
    if (includeRms) file << "rms_px" << c.rmsPx;
}

cv::Mat markerImage(int id = 7) {
    const auto c = testCalibration();
    cv::Mat marker, image;
    const auto dictionary = cv::aruco::getPredefinedDictionary(cv::aruco::DICT_4X4_50);
    cv::aruco::generateImageMarker(dictionary, id, 200, marker);
    const std::vector<cv::Point2f> source = {{0, 0}, {199, 0}, {199, 199}, {0, 199}};
    std::vector<cv::Point2f> target;
    cv::projectPoints(vt::markerObjectPoints(0.080), cv::Vec3d(3.0, 0.12, 0.08), cv::Vec3d(0.025, -0.015, 0.5), c.cameraMatrix, c.distortion, target);
    cv::warpPerspective(marker, image, cv::getPerspectiveTransform(source, target), c.imageSize, cv::INTER_NEAREST, cv::BORDER_CONSTANT, cv::Scalar(255));
    cv::cvtColor(image, image, cv::COLOR_GRAY2BGR);
    return image;
}

void statsMean() {
    vt::RunningStats stats;
    for (double value : {10.0, 20.0, 30.0}) stats.add(value);
    const auto r = stats.summary();
    require(r.count == 3 && near(r.mean, 20) && near(r.sampleStdDev, 10), "Moyenne ou ecart-type incorrect");
    require(near(r.min, 10) && near(r.max, 30), "Extrema incorrects");
}

void statsEdges() {
    vt::RunningStats stats;
    require(stats.summary().count == 0, "Etat vide incorrect");
    stats.add(42.0);
    require(near(stats.summary().sampleStdDev, 0), "Ecart-type d'une seule valeur");
    require(!stats.add(std::numeric_limits<double>::quiet_NaN()), "NaN accepte");
    require(!stats.add(std::numeric_limits<double>::infinity()), "Inf accepte");
    require(stats.summary().count == 1 && near(stats.summary().mean, 42), "Etat modifie apres rejet");
    vt::RunningStats large;
    for (double value : {100000001.0, 100000002.0, 100000003.0}) large.add(value);
    require(near(large.summary().sampleStdDev, 1), "Perte de precision statistique");
}

void markerGeometry() {
    require(vt::validMarkerSizeMm(80) && vt::validMarkerSizeMm(1000), "Taille valide rejetee");
    for (double value : {0.0, -5.0, 1001.0, std::numeric_limits<double>::infinity(), std::numeric_limits<double>::quiet_NaN()}) {
        require(!vt::validMarkerSizeMm(value), "Taille invalide acceptee");
    }
    const auto points = vt::markerObjectPoints(0.080);
    const std::vector<cv::Point3f> expected = {{-0.04f, 0.04f, 0}, {0.04f, 0.04f, 0}, {0.04f, -0.04f, 0}, {-0.04f, -0.04f, 0}};
    require(points.size() == 4, "Nombre de coins incorrect");
    for (std::size_t i = 0; i < 4; ++i) require(cv::norm(points[i] - expected[i]) < 1e-6, "Ordre ou unite des coins incorrect");
    bool rejected = false;
    try {
        vt::markerObjectPoints(-0.080);
    } catch (const std::invalid_argument&) {
        rejected = true;
    }
    require(rejected, "Construction de coins avec taille negative");
}

void poseMetrics() {
    const vt::Pose pose{cv::Vec3d(0, 0, 0), cv::Vec3d(0.03, 0.04, 0.12)};
    require(near(pose.depthM(), 0.12), "Profondeur incorrecte");
    require(near(pose.distanceM(), 0.13), "Distance euclidienne incorrecte");
}

void csvOutput() {
    const std::string path = "vt_test_output.csv";
    vt::CsvLogger log(path);
    require(log.good(), "Ouverture CSV impossible");
    log.write(1, 10, 2, vt::Pose{cv::Vec3d(0, 0, 0), cv::Vec3d(0.03, 0.04, 0.12)});
    log.write(2, 20, 3, std::nullopt);
    require(log.close(), "Echec fermeture CSV");
    std::ifstream file(path);
    std::string header, detected, absent, extra;
    std::getline(file, header);
    std::getline(file, detected);
    std::getline(file, absent);
    require(header == "frame,elapsed_ms,processing_ms,detected,t_x_m,t_y_m,t_z_m,distance_m", "En-tete incorrect");
    require(detected == "1,10.000,2.000,1,0.030000,0.040000,0.120000,0.130000", "Ligne detectee incorrecte");
    require(absent == "2,20.000,3.000,0,,,,", "Absence remplacee par une mesure");
    require(std::count(absent.begin(), absent.end(), ',') == 7 && !std::getline(file, extra), "Nombre de colonnes ou de lignes incorrect");
    file.close();
    std::filesystem::remove(path);
    vt::CsvLogger invalid("vt_missing_directory/measure.csv");
    require(!invalid.good(), "Erreur de chemin CSV ignoree");
}

void calibrationLoad() {
    const std::string path = "vt_test_valid.yaml";
    auto c = testCalibration();
    c.cameraMatrix.convertTo(c.cameraMatrix, CV_32F);
    c.distortion.convertTo(c.distortion, CV_32F);
    writeCalibrationFixture(path, c);
    const auto loaded = vt::loadCalibration(path);
    require(loaded.has_value(), "Calibration valide rejetee");
    require(loaded->imageSize == cv::Size(640, 480) && near(loaded->rmsPx, 0.5), "Metadonnees perdues");
    require(loaded->cameraMatrix.type() == CV_64F && loaded->distortion.type() == CV_64F, "Conversion des matrices absente");
    require(near(loaded->cameraMatrix.at<double>(0, 0), 800), "Focale modifiee");
    std::filesystem::remove(path);
}

void calibrationReject() {
    const std::string path = "vt_test_invalid.yaml";
    require(!vt::loadCalibration("vt_missing_file.yaml"), "Fichier absent accepte");
    {
        std::ofstream file(path);
        file << "ce fichier n'est pas du YAML OpenCV";
    }
    require(!vt::loadCalibration(path), "Fichier malforme accepte");
    for (int problem = 0; problem < 8; ++problem) {
        auto c = testCalibration();
        if (problem == 0) c.cameraMatrix = cv::Mat::eye(2, 2, CV_64F);
        if (problem == 1) c.cameraMatrix.at<double>(0, 0) = -800;
        if (problem == 2) c.distortion = cv::Mat::zeros(1, 3, CV_64F);
        if (problem == 3) c.imageSize.width = 0;
        if (problem == 4) c.rmsPx = std::numeric_limits<double>::quiet_NaN();
        if (problem == 5) c.distortion.at<double>(0, 0) = std::numeric_limits<double>::infinity();
        if (problem == 6) c.cameraMatrix.at<double>(2, 2) = 0;
        writeCalibrationFixture(path, c, problem != 7);
        require(!vt::loadCalibration(path), "Calibration incorrecte acceptee : " + std::to_string(problem));
    }
    std::filesystem::remove(path);
}

void calibrationSave() {
    const std::string path = "vt_test_saved.yaml";
    const std::string backup = path + ".bak";
    auto first = testCalibration();
    vt::saveCalibration(path, first);
    require(vt::loadCalibration(path).has_value(), "Calibration sauvegardee illisible");

    auto second = testCalibration();
    second.cameraMatrix.at<double>(0, 0) = 900;
    vt::saveCalibration(path, second);
    auto saved = vt::loadCalibration(path);
    auto previous = vt::loadCalibration(backup);
    require(saved && near(saved->cameraMatrix.at<double>(0, 0), 900), "Nouvelle calibration absente");
    require(previous && near(previous->cameraMatrix.at<double>(0, 0), 800), "Ancienne calibration perdue");

    auto invalid = testCalibration();
    invalid.cameraMatrix.at<double>(0, 0) = -1;
    bool rejected = false;
    try {
        vt::saveCalibration(path, invalid);
    } catch (const std::invalid_argument&) {
        rejected = true;
    }
    saved = vt::loadCalibration(path);
    previous = vt::loadCalibration(backup);
    require(rejected && saved && near(saved->cameraMatrix.at<double>(0, 0), 900), "Calibration valide ecrasee");
    require(previous && near(previous->cameraMatrix.at<double>(0, 0), 800), "Sauvegarde modifiee apres rejet");
    std::filesystem::remove(path);
    std::filesystem::remove(backup);
}

void trackerConfig() {
    auto c = testCalibration();
    bool rejected = false;
    try {
        vt::MarkerTracker tracker(c, 0.080, 50);
    } catch (const std::invalid_argument&) {
        rejected = true;
    }
    require(rejected, "ID invalide accepte");
    vt::MarkerTracker tracker(c, 0.080);
    c.cameraMatrix.setTo(0);
    c.distortion.setTo(100);
    cv::Mat annotated;
    require(tracker.detect(markerImage(), annotated).has_value(), "Matrices externes non copiees");
    rejected = false;
    try {
        tracker.detect(cv::Mat::zeros(240, 320, CV_8UC3), annotated);
    } catch (const std::invalid_argument&) {
        rejected = true;
    }
    require(rejected, "Resolution incoherente acceptee");
}

void syntheticDetection() {
    vt::MarkerTracker tracker(testCalibration(), 0.080);
    const cv::Mat frame = markerImage();
    const cv::Mat original = frame.clone();
    cv::Mat annotated;
    const auto pose = tracker.detect(frame, annotated);
    require(pose.has_value(), "Marqueur synthetique ID 7 absent");
    require(near(pose->depthM(), 0.5, 0.02), "Profondeur synthetique hors tolerance de 2 cm");
    require(cv::norm(pose->tvec - cv::Vec3d(0.025, -0.015, 0.5)) < 0.02, "Translation synthetique incorrecte");
    require(cv::norm(frame, original, cv::NORM_INF) == 0, "Image d'entree modifiee");
    require(cv::norm(frame, annotated, cv::NORM_INF) > 0, "Annotations absentes");
    cv::Mat rotated;
    cv::rotate(frame, rotated, cv::ROTATE_180);
    require(tracker.detect(rotated, annotated).has_value(), "Detection perdue apres rotation de 180 degres");
}

void markerLoss() {
    vt::MarkerTracker tracker(testCalibration(), 0.080);
    cv::Mat annotated;
    require(tracker.detect(markerImage(), annotated).has_value(), "Detection initiale absente");
    const cv::Mat blank(480, 640, CV_8UC3, cv::Scalar(255, 255, 255));
    require(!tracker.detect(blank, annotated), "Ancienne pose conservee apres disparition");
    require(cv::norm(blank, annotated, cv::NORM_INF) == 0, "Anciennes annotations conservees");
    require(!tracker.detect(markerImage(8), annotated), "Mauvais ID utilise pour la pose");
    require(!tracker.detect(cv::Mat(), annotated), "Image vide acceptee comme mesure");
    require(annotated.empty(), "Ancienne image conservee apres image vide");
    require(tracker.detect(markerImage(), annotated).has_value(), "Reapparition non geree");
}

int main(int argc, char** argv) {
    const std::vector<std::pair<std::string, std::function<void()>>> tests = {
        {"stats_mean", statsMean}, {"stats_edges", statsEdges}, {"marker_geometry", markerGeometry},
        {"pose_metrics", poseMetrics}, {"csv_output", csvOutput}, {"calibration_load", calibrationLoad},
        {"calibration_reject", calibrationReject}, {"calibration_save", calibrationSave},
        {"tracker_config", trackerConfig},
        {"synthetic_detection", syntheticDetection}, {"marker_loss", markerLoss}
    };
    int failures = 0, count = 0;
    for (const auto& test : tests) {
        if (argc > 1 && test.first != argv[1]) continue;
        ++count;
        try {
            test.second();
            std::cout << "OK : " << test.first << '\n';
        } catch (const std::exception& error) {
            ++failures;
            std::cerr << "ECHEC : " << test.first << " : " << error.what() << '\n';
        }
    }
    std::cout << count - failures << '/' << count << " tests reussis\n";
    return count > 0 && failures == 0 ? 0 : 1;
}
