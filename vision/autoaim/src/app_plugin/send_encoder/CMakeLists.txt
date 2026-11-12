# T8 SendEncoder —— 串口发送插件（0xA5/0xA4/0xA3 冻结 TX 编码）。
# 动态库名 libsend_encoder_plugin_lib.so 保持不变（config/runtime_config.json 引用）。
set(SEND_ENCODER_PLUGIN_TARGET send_encoder_plugin_lib)

# TX 编码纯函数独立成静态库：插件与 tests/tx_encode_test 共享同一份实现
# （tests/CMakeLists.txt 按 if(TARGET send_encoder_codec_lib) 守卫链接）。
# switch_config_lib：encode_vision 的方言参数类型（switch_cfg::Dialect）经
# PUBLIC 链接传递 include 路径（测试直接以参数驱动两种方言，不读单例）。
add_library(send_encoder_codec_lib STATIC src/packet_encoder.cpp)
# 该静态库被插件 SHARED 库与测试可执行文件共同链接，必须以 PIC 编译
set_target_properties(send_encoder_codec_lib PROPERTIES POSITION_INDEPENDENT_CODE ON)
target_include_directories(send_encoder_codec_lib PUBLIC
    ${CMAKE_CURRENT_SOURCE_DIR}/include
)
target_link_libraries(send_encoder_codec_lib PUBLIC protocol_lib switch_config_lib)

# 共享串口工具源码（common/ 的 include 路径经 protocol_lib PUBLIC 传递；
# serial_port.cpp 由各消费方自行编译，见 src/app_plugin/README.md §4）。
add_library(${SEND_ENCODER_PLUGIN_TARGET} SHARED
    src/SendEncoderPlugin.cpp
    src/ShmSendEncoder.cpp
    ${CMAKE_CURRENT_SOURCE_DIR}/../common/serial_port.cpp
)
target_include_directories(${SEND_ENCODER_PLUGIN_TARGET} PUBLIC
    ${CMAKE_CURRENT_SOURCE_DIR}/include
    ${CMAKE_CURRENT_SOURCE_DIR}/../include   # plugin_topics.hpp
)
target_link_libraries(${SEND_ENCODER_PLUGIN_TARGET} PUBLIC
    app_interface_lib
    class_loader_lib
    google_logger_lib
    protocol_lib
    send_encoder_codec_lib
    shm_link_lib
    switch_config_lib   # declare() 阶段 switch_cfg::dialect() fail-fast + 方言日志
)
