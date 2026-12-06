#include <opencv2/core.hpp>
#include <opencv2/highgui.hpp>
#include <opencv2/imgproc.hpp>
#include <opencv2/objdetect/aruco_detector.hpp>
#include <opencv2/videoio.hpp>

#include <algorithm>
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
    cv::VideoCapture camera(id);
    if (!camera.isOpened()) throw std::runtime_error("Camera indisponible : essayer 1 ou verifier Windows");
    camera.set(cv::CAP_PROP_FRAME_WIDTH, 640);
    camera.set(cv::CAP_PROP_FRAME_HEIGHT, 480);
    const auto dictionary = cv::aruco::getPredefinedDictionary(cv::aruco::DICT_4X4_50);
    cv::aruco::ArucoDetector detector(dictionary);
    cv::Mat frame;
    while (camera.read(frame) && !frame.empty()) {
        std::vector<int> ids;
        std::vector<std::vector<cv::Point2f>> corners;
        detector.detectMarkers(frame, corners, ids);
        if (!ids.empty()) {
            cv::aruco::drawDetectedMarkers(frame, corners, ids);
        }
        const bool found = std::find(ids.begin(), ids.end(), 7) != ids.end();
        const cv::Scalar color = found ? cv::Scalar(0, 230, 100) : cv::Scalar(0, 100, 255);
        cv::putText(frame, found ? "ID 7 detecte" : "ID 7 non detecte", cv::Point(12, 30), cv::FONT_HERSHEY_SIMPLEX, 0.65, color, 2);
        cv::imshow("VT - Detecter ID 7 (q)", frame);
        const int key = cv::waitKey(20) & 0xFF;
        if (key == 'q' || key == 27 || cv::getWindowProperty("VT - Detecter ID 7 (q)", cv::WND_PROP_VISIBLE) < 1.0) break;
    }
    cv::destroyAllWindows();
    if (frame.empty()) throw std::runtime_error("Aucune image recue de la camera");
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
