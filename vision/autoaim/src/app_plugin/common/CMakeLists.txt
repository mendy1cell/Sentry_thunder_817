# 冻结串口协议共享库（字节级资产，去 ROS 依赖）。
# 注意: 本目录 add_subdirectory(common) 的接线（src/app_plugin/CMakeLists.txt）由编排者在
# T2 完成后处理，本文件不得修改 src/app_plugin/CMakeLists.txt。

set(protocol_lib_sources
    protocol/crc.cpp
    protocol/parser.cpp
)

add_library(protocol_lib STATIC ${protocol_lib_sources})

# PUBLIC 暴露 common/ 目录，使消费方可用 #include "protocol/packet.hpp" 等
target_include_directories(protocol_lib PUBLIC
    ${CMAKE_CURRENT_SOURCE_DIR}
)

# 链接 app_interface_lib（INTERFACE，传递 time_lib → timetool::Timestamp 类型可用）
target_link_libraries(protocol_lib PUBLIC app_interface_lib)
