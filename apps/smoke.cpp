#include <opencv2/core.hpp>
#include <opencv2/highgui.hpp>
#include <opencv2/videoio.hpp>

#include <iostream>
#include <stdexcept>
#include <string>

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
    std::cout << "OpenCV " << CV_VERSION << ", camera " << id << '\n';
    cv::VideoCapture camera(id);
    if (!camera.isOpened()) {
        std::cerr << "Camera indisponible. Essayez 1 ou verifiez Windows.\n";
        return 2;
    }
    camera.set(cv::CAP_PROP_FRAME_WIDTH, 640);
    camera.set(cv::CAP_PROP_FRAME_HEIGHT, 480);
    cv::Mat frame;
    while (camera.read(frame) && !frame.empty()) {
        cv::imshow("VT - Camera (q)", frame);
        const int key = cv::waitKey(20) & 0xFF;
        if (key == 'q' || key == 27 || cv::getWindowProperty("VT - Camera (q)", cv::WND_PROP_VISIBLE) < 1.0) break;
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
