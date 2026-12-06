cmake_minimum_required(VERSION 3.20)
project(VisionTrack LANGUAGES CXX)
set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)

find_package(OpenCV 5 REQUIRED)
message(STATUS "OpenCV detected: ${OpenCV_VERSION}")

add_library(vt_core src/stats.cpp src/tracker.cpp src/logger.cpp)
target_include_directories(vt_core PUBLIC include ${OpenCV_INCLUDE_DIRS})
target_link_libraries(vt_core PUBLIC ${OpenCV_LIBS})

add_executable(vt_smoke apps/smoke.cpp)
add_executable(vt_detect apps/detect.cpp)
add_executable(vt_calibrate apps/calibrate.cpp)
add_executable(visiontrack apps/visiontrack.cpp)
add_executable(vt_tests tests/test_core.cpp)

foreach(app IN ITEMS vt_smoke vt_detect vt_calibrate visiontrack vt_tests)
    target_link_libraries(${app} PRIVATE vt_core)
endforeach()

foreach(target IN ITEMS vt_core vt_smoke vt_detect vt_calibrate visiontrack vt_tests)
    if(MSVC)
        target_compile_options(${target} PRIVATE /W4)
    else()
        target_compile_options(${target} PRIVATE -Wall -Wextra -Wpedantic)
    endif()
endforeach()

enable_testing()
foreach(test IN ITEMS
    stats_mean stats_edges marker_geometry pose_metrics csv_output
    calibration_load calibration_reject calibration_save
    tracker_config synthetic_detection marker_loss
)
    add_test(NAME ${test} COMMAND vt_tests ${test})
endforeach()
