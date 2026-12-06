set(RECEIVE_DECODER_PLUGIN_TARGET receive_decoder_plugin_lib)

# 真实 ReceiveDecoder 插件（T3）：串口接收 + 冻结协议 RX 解析。
# MockReceiveDecoder（无串口调试）：同库第二个 REGISTER（多注册先例：
# libNNdetect_lib.so 内 RearThunderDetector 与 ThunderDetector 同库注册），合成
# ECSData/GimbalState，与真 ReceiveDecoder 声明相同输出 channel 而互斥装配。
# 库名保持 libreceive_decoder_plugin_lib.so 不变（兼容 runtime_config.json）。
add_library(${RECEIVE_DECODER_PLUGIN_TARGET} SHARED
    src/RmReceiveDecoder.cpp
    src/MockReceiveDecoder.cpp
    src/ShmReceiveDecoder.cpp
    # 共享串口工具（G5 termios 单一权威）。serial_port.cpp 目前不属于任何目标
    # （common/CMakeLists.txt 只编 protocol_lib），在此直接编入本插件；
    # SendEncoder（T8）将另行编入自己的库（各 .so 内部副本，无链接期冲突）。
    ${CMAKE_CURRENT_SOURCE_DIR}/../common/serial_port.cpp
)

target_include_directories(${RECEIVE_DECODER_PLUGIN_TARGET} PUBLIC
    ${CMAKE_CURRENT_SOURCE_DIR}/include
    ${CMAKE_CURRENT_SOURCE_DIR}/../common
    ${CMAKE_CURRENT_SOURCE_DIR}/../include
)

target_link_libraries(${RECEIVE_DECODER_PLUGIN_TARGET} PUBLIC
    app_interface_lib
    class_loader_lib
    google_logger_lib
    protocol_lib
    switch_config_lib
    shm_link_lib
    foxglove_viz
)
