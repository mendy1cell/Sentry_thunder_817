set(CMAKE_CXX_STANDARD 20)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

file(GLOB_RECURSE FOXGLOVE_VIZ_SRC
    ${CMAKE_CURRENT_SOURCE_DIR}/src/*.cpp
    ${CMAKE_CURRENT_SOURCE_DIR}/src/*.c
)

# viz_config（visualize.json 热重载）走 cv::FileStorage；ImagePublisher 的 JPEG
# 编码走 imgcodecs；配置读取复用 config_loader_lib（ReJson mtime 检测）。
find_package(OpenCV REQUIRED COMPONENTS core imgcodecs)

add_library(foxglove_viz SHARED ${FOXGLOVE_VIZ_SRC})

target_include_directories(foxglove_viz PUBLIC
    ${CMAKE_CURRENT_SOURCE_DIR}/inc
)

target_link_libraries(foxglove_viz PUBLIC
    foxglove_lib
    time_lib
    config_loader_lib
    opencv_core
)

target_link_libraries(foxglove_viz PRIVATE opencv_imgcodecs)
