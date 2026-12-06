#include "visiontrack/tracker.hpp"

#include <opencv2/calib.hpp>
#include <opencv2/core.hpp>
#include <opencv2/highgui.hpp>
#include <opencv2/imgproc.hpp>
#include <opencv2/objdetect.hpp>
#include <opencv2/videoio.hpp>

#include <cmath>
#include <iostream>
#include <stdexcept>
#include <string>
#include <vector>

int run(int argc, char** argv) {
    if (argc == 2 && std::string(argv[1]) == "--help") {
        std::cout << "Usage : executable [index_camera]\n";
        return 0;
    }
    if (argc > 2) throw std::invalid_argument("Un seul index camera est attendu");
    const std::string value = argc > 1 ? argv[1] : "0";
    std::size_t used = 0;
    const int id = std::stoi(value, &used);
    if (used != value.size() || id < 0) throw std::invalid_argument("Index camera invalide");
    constexpr float squareM = 0.022f;
    const cv::Size innerCorners(7, 5);
    cv::VideoCapture camera(id);
    if (!camera.isOpened()) throw std::runtime_error("Camera indisponible");
    camera.set(cv::CAP_PROP_FRAME_WIDTH, 640);
    camera.set(cv::CAP_PROP_FRAME_HEIGHT, 480);

    std::vector<cv::Point3f> board;
    for (int row = 0; row < innerCorners.height; ++row) {
        for (int col = 0; col < innerCorners.width; ++col) {
            board.emplace_back(col * squareM, row * squareM, 0.0f);
        }
    }

    std::vector<std::vector<cv::Point3f>> worldViews;
    std::vector<std::vector<cv::Point2f>> imageViews;
    cv::Size imageSize;
    std::cout << "c: capturer une vue variee ; q: calculer et terminer (12+ vues)\n";
    std::cout << "Echap : annuler. Le fichier existant sera sauvegarde dans calibration.yaml.bak.\n";
    while (true) {
        cv::Mat frame;
        if (!camera.read(frame) || frame.empty()) throw std::runtime_error("Flux camera interrompu");
        if (imageSize.empty()) {
            imageSize = frame.size();
            std::cout << "Resolution effective : " << frame.cols << 'x' << frame.rows << '\n';
        }
        if (frame.size() != imageSize) throw std::runtime_error("Resolution modifiee pendant la collecte : recommencer");
        cv::Mat gray;
        cv::cvtColor(frame, gray, cv::COLOR_BGR2GRAY);
        std::vector<cv::Point2f> corners;
        const bool found = cv::findChessboardCorners(gray, innerCorners, corners, cv::CALIB_CB_ADAPTIVE_THRESH | cv::CALIB_CB_NORMALIZE_IMAGE);
        if (found) {
            cv::cornerSubPix(gray, corners, cv::Size(11, 11), cv::Size(-1, -1), cv::TermCriteria(cv::TermCriteria::EPS | cv::TermCriteria::COUNT, 30, 0.001));
            cv::drawChessboardCorners(frame, innerCorners, corners, found);
        }
        cv::putText(frame, "Vues: " + std::to_string(imageViews.size()) + " (c / q)", cv::Point(10, 30), cv::FONT_HERSHEY_SIMPLEX, 0.7, cv::Scalar(0, 220, 220), 2);
        cv::imshow("VT - Calibration (c: vue, q: calcul)", frame);
        const int key = cv::waitKey(25) & 0xFF;
        if (key == 27 || cv::getWindowProperty("VT - Calibration (c: vue, q: calcul)", cv::WND_PROP_VISIBLE) < 1.0) {
            std::cout << "Calibration annulee\n";
            return 1;
        }
        if (key == 'q') break;
        if (key == 'c') {
            if (!found) {
                std::cout << "Damier non detecte: vue ignoree\n";
                continue;
            }
            worldViews.push_back(board);
            imageViews.push_back(corners);
            std::cout << "Vue " << imageViews.size() << ", " << imageSize.width << "x" << imageSize.height << '\n';
        }
    }
    cv::destroyAllWindows();
    if (imageViews.size() < 12) {
        std::cerr << "Au moins 12 vues distinctes sont necessaires; recues: " << imageViews.size() << '\n';
        return 3;
    }
    cv::Mat cameraMatrix, distortion;
    std::vector<cv::Mat> rvecs, tvecs;
    const double rms = cv::calibrateCamera(worldViews, imageViews, imageSize, cameraMatrix, distortion, rvecs, tvecs);
    if (!std::isfinite(rms) || cameraMatrix.empty() || distortion.empty()) {
        std::cerr << "Calibration impossible\n";
        return 4;
    }
    vt::saveCalibration("calibration.yaml", {cameraMatrix, distortion, imageSize, rms});
    std::cout << "calibration.yaml cree. RMS reprojection = " << rms << " pixels\n";
    if (rms > 2.0) std::cerr << "RMS eleve: revoir nettete et diversite des vues.\n";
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
