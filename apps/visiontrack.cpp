#include "visiontrack/logger.hpp"
#include "visiontrack/stats.hpp"
#include "visiontrack/tracker.hpp"

#include <opencv2/highgui.hpp>
#include <opencv2/imgproc.hpp>
#include <opencv2/videoio.hpp>

#include <algorithm>
#include <chrono>
#include <iomanip>
#include <iostream>
#include <sstream>
#include <stdexcept>
#include <string>

struct Options {
    int cameraId = 0;
    double markerMm = 80.0;
    std::string calibration = "calibration.yaml";
    std::string csv = "measures.csv";
};

Options parseOptions(int argc, char** argv) {
    Options options;
    for (int i = 1; i < argc; ++i) {
        const std::string option = argv[i];
        if (i + 1 >= argc) throw std::invalid_argument("Valeur manquante pour " + option);
        const std::string value = argv[++i];
        std::size_t used = 0;
        if (option == "--camera") {
            options.cameraId = std::stoi(value, &used);
            if (used != value.size() || options.cameraId < 0) throw std::invalid_argument("Index camera invalide");
        } else if (option == "--size-mm") {
            options.markerMm = std::stod(value, &used);
            if (used != value.size() || !vt::validMarkerSizeMm(options.markerMm)) throw std::invalid_argument("Taille invalide (0 < mm <= 1000)");
        } else if (option == "--calib") {
            options.calibration = value;
        } else if (option == "--csv") {
            options.csv = value;
        } else {
            throw std::invalid_argument("Option inconnue : " + option);
        }
    }
    return options;
}

std::string formatNumber(double value, int digits) {
    std::ostringstream text;
    text << std::fixed << std::setprecision(digits) << value;
    return text.str();
}

void drawInfo(cv::Mat& frame, const std::optional<vt::Pose>& pose, double processMs) {
    const int height = std::min(120, frame.rows);
    cv::Mat panel = frame(cv::Rect(0, 0, frame.cols, height));
    cv::Mat background(panel.size(), panel.type(), cv::Scalar(20, 20, 20));
    cv::addWeighted(panel, 0.25, background, 0.75, 0.0, panel);
    const cv::Scalar color = pose ? cv::Scalar(100, 240, 150) : cv::Scalar(90, 150, 255);
    cv::putText(frame, pose ? "VisionTrack | ArUco 7" : "VisionTrack | ID 7 non detecte", cv::Point(12, 27), cv::FONT_HERSHEY_SIMPLEX, 0.65, color, 2, cv::LINE_AA);
    if (pose) {
        cv::putText(frame, "Profondeur : " + formatNumber(pose->depthM(), 3) + " m", cv::Point(12, 56), cv::FONT_HERSHEY_SIMPLEX, 0.6, cv::Scalar(245, 245, 245), 1, cv::LINE_AA);
        cv::putText(frame, "Distance   : " + formatNumber(pose->distanceM(), 3) + " m", cv::Point(12, 82), cv::FONT_HERSHEY_SIMPLEX, 0.6, cv::Scalar(245, 245, 245), 1, cv::LINE_AA);
    }
    cv::putText(frame, "Traitement : " + formatNumber(processMs, 1) + " ms | q : quitter", cv::Point(12, 108), cv::FONT_HERSHEY_SIMPLEX, 0.5, cv::Scalar(210, 210, 210), 1, cv::LINE_AA);
}

int run(int argc, char** argv) {
    if (argc == 2 && std::string(argv[1]) == "--help") {
        std::cout << "Usage: visiontrack [--camera 0] [--size-mm 80] [--calib calibration.yaml] [--csv measures.csv]\n";
        return 0;
    }
    const Options options = parseOptions(argc, argv);
    const auto calibration = vt::loadCalibration(options.calibration);
    if (!calibration) throw std::runtime_error("Calibration manquante ou invalide : " + options.calibration);
    vt::MarkerTracker tracker(*calibration, options.markerMm / 1000.0);
    cv::VideoCapture camera(options.cameraId);
    if (!camera.isOpened()) throw std::runtime_error("Camera indisponible : essayer --camera 1 ou verifier Windows");
    camera.set(cv::CAP_PROP_FRAME_WIDTH, calibration->imageSize.width);
    camera.set(cv::CAP_PROP_FRAME_HEIGHT, calibration->imageSize.height);
    cv::Mat frame;
    if (!camera.read(frame) || frame.empty()) throw std::runtime_error("Aucune image recue de la camera");
    if (frame.size() != calibration->imageSize) throw std::runtime_error("Resolution differente de la calibration : recalibrer la camera");
    vt::CsvLogger log(options.csv);
    if (!log.good()) throw std::runtime_error("Ecriture CSV impossible : " + options.csv);
    std::cout << "Resolution : " << frame.cols << 'x' << frame.rows << " | CSV : " << options.csv << '\n';
    vt::RunningStats processStats, depthStats, distanceStats;
    std::size_t frames = 0, detected = 0;
    const auto start = std::chrono::steady_clock::now();
    const std::string title = "VisionTrack";
    while (true) {
        if (frame.size() != calibration->imageSize) throw std::runtime_error("Resolution camera modifiee : refaire la calibration");
        const auto tick = std::chrono::steady_clock::now();
        cv::Mat annotated;
        const auto pose = tracker.detect(frame, annotated);
        const auto stop = std::chrono::steady_clock::now();
        const double processMs = std::chrono::duration<double, std::milli>(stop - tick).count();
        const double elapsedMs = std::chrono::duration<double, std::milli>(stop - start).count();
        ++frames;
        processStats.add(processMs);
        log.write(frames, elapsedMs, processMs, pose);
        if (!log.good()) throw std::runtime_error("Erreur pendant l'ecriture du CSV");
        if (pose) {
            ++detected;
            depthStats.add(pose->depthM());
            distanceStats.add(pose->distanceM());
        }
        drawInfo(annotated, pose, processMs);
        cv::imshow(title, annotated);
        const int key = cv::waitKey(10) & 0xFF;
        if (key == 'q' || key == 27 || cv::getWindowProperty(title, cv::WND_PROP_VISIBLE) < 1.0) break;
        if (!camera.read(frame) || frame.empty()) throw std::runtime_error("Flux camera interrompu ; CSV partiel conserve");
    }
    if (!log.close()) throw std::runtime_error("Impossible de terminer l'ecriture du CSV");
    cv::destroyAllWindows();
    const auto process = processStats.summary();
    const auto depth = depthStats.summary();
    const auto distance = distanceStats.summary();
    std::cout << std::fixed << std::setprecision(3);
    std::cout << "Images : " << frames << " | Detections : " << detected << " (" << 100.0 * detected / frames << " %)\n";
    std::cout << "Traitement moyen : " << process.mean << " ms\n";
    if (depth.count > 0) {
        std::cout << "Profondeur : moyenne " << depth.mean << " m | min " << depth.min << " m | max " << depth.max << " m | ecart-type " << depth.sampleStdDev << " m\n";
        std::cout << "Distance moyenne : " << distance.mean << " m\n";
    }
    std::cout << "CSV enregistre : " << options.csv << '\n';
    return 0;
}

int main(int argc, char** argv) {
    try {
        return run(argc, argv);
    } catch (const std::exception& error) {
        std::cerr << "Erreur : " << error.what() << '\n';
        return 1;
    }
}
