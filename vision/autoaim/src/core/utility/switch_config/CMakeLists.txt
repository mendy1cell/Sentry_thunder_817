set(CMAKE_CXX_STANDARD 20)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

set(lib_name switch_config)

# 部署开关（config/switches.json）：cv::FileStorage 解析 + ReJson mtime 检测
# 复用 config_loader_lib；无 glog 依赖（WARNING 走 std::cerr，同 viz_config）。
find_package(OpenCV REQUIRED COMPONENTS core)

add_library(${lib_name}_lib SHARED
    src/switch_config/switch_config.cpp
)

target_compile_features(${lib_name}_lib PUBLIC cxx_std_20)

target_include_directories(${lib_name}_lib PUBLIC
    ${CMAKE_CURRENT_SOURCE_DIR}/inc
)

target_link_libraries(${lib_name}_lib PUBLIC
    config_loader_lib
    opencv_core
)
