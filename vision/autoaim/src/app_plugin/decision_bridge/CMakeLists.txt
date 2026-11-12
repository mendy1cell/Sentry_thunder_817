# T12 DecisionBridge —— 框架 ⇄ ROS 决策层 UDP 双向桥（框架侧插件）。
# 动态库名 libdecision_bridge_plugin_lib.so（config/runtime_config.json 引用；
# 桥条目由 T9 装配时加入，本任务不改 runtime_config.json）。
# 协议 codec 头文件 bridge_protocol.hpp 位于 src/app_plugin/include/（单一事实来源），
# 收发核心 bridge_core.hpp 无日志依赖，与 tests/bridge_loopback_test.cpp 共享。
set(DECISION_BRIDGE_PLUGIN_TARGET decision_bridge_plugin_lib)

add_library(${DECISION_BRIDGE_PLUGIN_TARGET} SHARED
    src/DecisionBridgePlugin.cpp
)
target_include_directories(${DECISION_BRIDGE_PLUGIN_TARGET} PUBLIC
    ${CMAKE_CURRENT_SOURCE_DIR}/include
    ${CMAKE_CURRENT_SOURCE_DIR}/../include   # plugin_topics.hpp / bridge_protocol.hpp
)
target_link_libraries(${DECISION_BRIDGE_PLUGIN_TARGET} PUBLIC
    app_interface_lib
    class_loader_lib
    google_logger_lib
    protocol_lib        # 冻结 CRC16（桥协议复用，docs/BRIDGE_SPEC.md §3）
)
