# T7 PlannerControl —— 前后目标选择与发火决策插件。
# 动态库名 libfire_control_system_plugin_lib.so 保持不变（config/runtime_config.json 引用）。
set(FIRE_CONTROL_SYSTEM_PLUGIN_TARGET fire_control_system_plugin_lib)

# 选靶纯函数独立成静态库：插件与 tests/target_selector_test 共享同一份实现
# （tests/CMakeLists.txt 按 if(TARGET fire_control_selector_lib) 守卫链接）。
add_library(fire_control_selector_lib STATIC src/target_selector.cpp)
# 该静态库被插件 SHARED 库与测试可执行文件共同链接，必须以 PIC 编译
set_target_properties(fire_control_selector_lib PROPERTIES POSITION_INDEPENDENT_CODE ON)
target_include_directories(fire_control_selector_lib PUBLIC
    ${CMAKE_CURRENT_SOURCE_DIR}/include
    ${CMAKE_CURRENT_SOURCE_DIR}/../include   # common/ (math.hpp) — task 6
)
target_link_libraries(fire_control_selector_lib PUBLIC app_interface_lib)

add_library(${FIRE_CONTROL_SYSTEM_PLUGIN_TARGET} SHARED src/PlannerControl.cpp)
target_include_directories(${FIRE_CONTROL_SYSTEM_PLUGIN_TARGET} PUBLIC
    ${CMAKE_CURRENT_SOURCE_DIR}/include
    ${CMAKE_CURRENT_SOURCE_DIR}/../include   # plugin_topics.hpp
)
target_link_libraries(${FIRE_CONTROL_SYSTEM_PLUGIN_TARGET} PUBLIC
    app_interface_lib
    class_loader_lib
    google_logger_lib
    fire_control_selector_lib
    foxglove_viz
    # Vendored power_rune entry points (get_rune_data) for the rune_engine
    # switch; interface-only — transitively links power_rune_lib, plugins must
    # not include power_rune internal headers (T1).
    power_rune_interface_lib
)
