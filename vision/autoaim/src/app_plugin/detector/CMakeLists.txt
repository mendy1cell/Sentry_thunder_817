# gen2 NN detectors (ThunderDetector + RearThunderDetector, vendored
# NNdeployment lib) AND the classic OpenCV detector (ClassicDetector, plan T10
# — config-swappable alternative on the same topics) — all registered in the
# single libNNdetect_lib.so (multi-REGISTER per .so precedent:
# RearThunderDetector). The gen1 NN chain (4 detector sources + rune core +
# 3 legacy models) was retired in task 9; rollback anchor: tag gen1-baseline.
#
# Links: app_interface_lib + class_loader_lib + google_logger_lib (plugin
# contract) + config_loader_lib (JSON params) + openvino::runtime (inference)
# + OpenCV core/imgproc/calib3d/dnn (dnn feeds the classic mlp.onnx number
# classifier).

set(lib_name NNdetect)

# OpenVINO 2025.x — hint hoisted to top-level CMakeLists.txt (single authority).
find_package(OpenVINO REQUIRED CONFIG)

find_package(OpenCV REQUIRED COMPONENTS core imgproc imgcodecs calib3d dnn)

add_library(${lib_name}_lib SHARED
    src/ThunderDetector.cpp
    src/RearThunderDetector.cpp
    src/classic_detector.cpp
    src/ClassicDetector.cpp)

target_include_directories(${lib_name}_lib PUBLIC
    ${CMAKE_CURRENT_SOURCE_DIR}/include
    ${CMAKE_CURRENT_SOURCE_DIR}/src
    ${CMAKE_CURRENT_SOURCE_DIR}/../include)

target_link_libraries(${lib_name}_lib PUBLIC
    app_interface_lib
    class_loader_lib
    google_logger_lib
    config_loader_lib
    foxglove_viz
    opencv_core opencv_imgproc opencv_imgcodecs opencv_calib3d opencv_dnn
    openvino::runtime
    NNdeployment_lib)
