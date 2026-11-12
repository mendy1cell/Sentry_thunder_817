# 仿真接入层（rm_aim_sim）: 只在仿真里存在、与实车有差异的东西都放在这个目录。
#   mcu_model/  下位机弹道+自瞄控制逻辑的 C++ 移植（纯函数，无框架依赖）
#   sim_link/   rm_aim_sim 本机共享内存协议客户端
#   plugins/    仿真版 ReceiveDecoder / CameraManager / SendEncoder（libsim_plugin_lib.so）
#   config/     仿真专用配置叠加层 + Godot 场景配置
#   scripts/    暂存运行目录并启动
# 实车构建不受影响: 没有 nlohmann_json 时整个目录自动跳过；也可 -DBUILD_SIM_PLUGIN=OFF。

find_package(nlohmann_json QUIET)
if(NOT nlohmann_json_FOUND)
    message(WARNING "sim_plugin skipped: nlohmann_json not found (apt install nlohmann-json3-dev)")
    return()
endif()
find_package(OpenCV REQUIRED COMPONENTS core imgproc)

# ---- 下位机模型（纯 C++，PIC 静态库，供插件 .so 与测试共用）----
add_library(sim_mcu_model_lib STATIC
    mcu_model/solve_trajectory.cpp
    mcu_model/auto_aim.cpp
)
set_target_properties(sim_mcu_model_lib PROPERTIES POSITION_INDEPENDENT_CODE ON)
target_include_directories(sim_mcu_model_lib PUBLIC ${CMAKE_CURRENT_SOURCE_DIR}/mcu_model)

# ---- 仿真协议客户端 ----
add_library(sim_link_lib STATIC sim_link/sim_client.cpp)
set_target_properties(sim_link_lib PROPERTIES POSITION_INDEPENDENT_CODE ON)
target_include_directories(sim_link_lib PUBLIC ${CMAKE_CURRENT_SOURCE_DIR}/sim_link)
target_link_libraries(sim_link_lib PUBLIC opencv_core PRIVATE opencv_imgproc nlohmann_json::nlohmann_json)

# ---- 三个仿真插件，同一个 .so（共享 SimHub 单例，仿真通道只允许一个客户端）----
# 库名 libsim_plugin_lib.so 被 config/sim/runtime_config.json 引用。
add_library(sim_plugin_lib SHARED
    plugins/SimGimbalRx.cpp
    plugins/SimCameraSource.cpp
    plugins/SimCommandTx.cpp
    plugins/sim_config.cpp
    plugins/sim_hub.cpp
)
target_include_directories(sim_plugin_lib PUBLIC
    ${CMAKE_CURRENT_SOURCE_DIR}/plugins
    ${CMAKE_SOURCE_DIR}/src/app_plugin/include   # plugin_topics.hpp, common/paths.hpp
)
target_link_libraries(sim_plugin_lib PUBLIC
    app_interface_lib
    class_loader_lib
    google_logger_lib
    sim_mcu_model_lib
    sim_link_lib
    opencv_core
)

# ---- 单测（自带，不依赖 tests/ 目录的通配规则）----
find_package(GTest QUIET)
if(GTest_FOUND)
    add_executable(sim_mcu_model_test tests/mcu_model_test.cpp)
    target_link_libraries(sim_mcu_model_test PRIVATE sim_mcu_model_lib GTest::gtest GTest::gtest_main pthread)
    add_test(NAME sim_mcu_model_test COMMAND sim_mcu_model_test)
endif()
