cmake_minimum_required(VERSION 3.16)
project(sentry_hardware_bridge VERSION 0.1.0 LANGUAGES CXX)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)

find_package(ament_cmake REQUIRED)
find_package(auto_aim_interfaces REQUIRED)
find_package(diagnostic_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(rclcpp REQUIRED)
find_package(rm_decision_interfaces REQUIRED)
find_package(tf2 REQUIRED)
find_package(tf2_geometry_msgs REQUIRED)
find_package(tf2_ros REQUIRED)
find_package(visualization_msgs REQUIRED)
find_package(yaml_cpp_vendor REQUIRED)
find_package(yaml-cpp REQUIRED)

add_library(${PROJECT_NAME}
  src/crc.cpp
  src/decoder.cpp
  src/decode_rx.cpp
  src/decode_tx.cpp
  src/encoder.cpp
  src/encode_commands.cpp
  src/encode_twist.cpp
  src/mapping.cpp
  src/mapping_metadata.cpp
  src/packet_metadata.cpp)
add_library(${PROJECT_NAME}::${PROJECT_NAME} ALIAS ${PROJECT_NAME})
target_include_directories(${PROJECT_NAME}
  PUBLIC
    $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
    $<INSTALL_INTERFACE:include>)
target_compile_options(${PROJECT_NAME} PRIVATE -Wall -Wextra -Wpedantic -Werror)

add_library(${PROJECT_NAME}_transport
  src/runtime_config.cpp
  src/runtime_config_numeric.cpp
  src/runtime_config_yaml.cpp
  src/posix_transport.cpp
  src/posix_device_filesystem.cpp
  src/stream_parser.cpp
  src/bridge_core.cpp
  src/shm_region.cpp
  src/shm_vision_link.cpp)
target_include_directories(${PROJECT_NAME}_transport
  PUBLIC
    $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
    $<INSTALL_INTERFACE:include>)
target_link_libraries(${PROJECT_NAME}_transport PUBLIC ${PROJECT_NAME} yaml-cpp rt)
target_compile_options(${PROJECT_NAME}_transport PRIVATE -Wall -Wextra -Wpedantic -Werror)

add_library(${PROJECT_NAME}_node src/hardware_bridge_node.cpp)
target_include_directories(${PROJECT_NAME}_node
  PUBLIC
    $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
    $<INSTALL_INTERFACE:include>)
target_link_libraries(${PROJECT_NAME}_node ${PROJECT_NAME}_transport)
ament_target_dependencies(${PROJECT_NAME}_node
  auto_aim_interfaces diagnostic_msgs geometry_msgs rclcpp
  rm_decision_interfaces tf2 tf2_geometry_msgs tf2_ros visualization_msgs)
target_compile_options(${PROJECT_NAME}_node PRIVATE -Wall -Wextra -Wpedantic -Werror)

add_executable(hardware_bridge src/hardware_bridge_main.cpp)
target_link_libraries(hardware_bridge ${PROJECT_NAME}_node)
ament_target_dependencies(hardware_bridge rclcpp)
target_compile_options(hardware_bridge PRIVATE -Wall -Wextra -Wpedantic -Werror)

install(TARGETS ${PROJECT_NAME} ${PROJECT_NAME}_transport
  EXPORT export_${PROJECT_NAME}
  ARCHIVE DESTINATION lib
  LIBRARY DESTINATION lib
  RUNTIME DESTINATION bin)
install(TARGETS hardware_bridge RUNTIME DESTINATION lib/${PROJECT_NAME})
install(DIRECTORY include/ DESTINATION include)
install(DIRECTORY launch DESTINATION share/${PROJECT_NAME})
install(DIRECTORY config test/fixtures DESTINATION share/${PROJECT_NAME})
install(FILES README.md DESTINATION share/${PROJECT_NAME})

ament_export_targets(export_${PROJECT_NAME} HAS_LIBRARY_TARGET)
ament_export_include_directories(include)
ament_export_libraries(${PROJECT_NAME})

if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)
  ament_add_gtest(test_crc test/test_crc.cpp)
  target_link_libraries(test_crc ${PROJECT_NAME})
  target_compile_options(test_crc PRIVATE -Wall -Wextra -Wpedantic -Werror)
  target_compile_definitions(test_crc PRIVATE
    SENTRY_TEST_FIXTURE_PATH="${CMAKE_CURRENT_SOURCE_DIR}/test/fixtures/mcu_golden_frames.bin")

  ament_add_gtest(test_decode_fixtures test/test_decode_fixtures.cpp)
  target_link_libraries(test_decode_fixtures ${PROJECT_NAME})
  target_compile_options(test_decode_fixtures PRIVATE -Wall -Wextra -Wpedantic -Werror)
  target_compile_definitions(test_decode_fixtures PRIVATE
    SENTRY_TEST_FIXTURE_PATH="${CMAKE_CURRENT_SOURCE_DIR}/test/fixtures/mcu_golden_frames.bin")

  ament_add_gtest(test_encode test/test_encode.cpp)
  target_link_libraries(test_encode ${PROJECT_NAME})
  target_compile_options(test_encode PRIVATE -Wall -Wextra -Wpedantic -Werror)
  target_compile_definitions(test_encode PRIVATE
    SENTRY_TEST_FIXTURE_PATH="${CMAKE_CURRENT_SOURCE_DIR}/test/fixtures/mcu_golden_frames.bin")

  ament_add_gtest(test_mapping test/test_mapping.cpp)
  target_link_libraries(test_mapping ${PROJECT_NAME})
  target_compile_options(test_mapping PRIVATE -Wall -Wextra -Wpedantic -Werror)

  ament_add_gtest(test_malformed_fuzz test/test_malformed_fuzz.cpp)
  target_link_libraries(test_malformed_fuzz ${PROJECT_NAME})
  target_compile_options(test_malformed_fuzz PRIVATE -Wall -Wextra -Wpedantic -Werror)
  target_compile_definitions(test_malformed_fuzz PRIVATE
    SENTRY_TEST_FIXTURE_PATH="${CMAKE_CURRENT_SOURCE_DIR}/test/fixtures/mcu_golden_frames.bin")

  ament_add_gtest(test_source_contract test/test_source_contract.cpp)
  target_compile_options(test_source_contract PRIVATE -Wall -Wextra -Wpedantic -Werror)
  target_compile_definitions(test_source_contract PRIVATE
    SENTRY_PACKAGE_SOURCE_PATH="${CMAKE_CURRENT_SOURCE_DIR}")

  ament_add_gtest(test_transport_profile
    test/test_transport_profile.cpp
    test/test_strict_runtime_config.cpp
    test/test_numeric_runtime_config.cpp
    test/test_posix_transport.cpp)
  target_link_libraries(test_transport_profile ${PROJECT_NAME}_transport util)
  target_compile_options(test_transport_profile PRIVATE -Wall -Wextra -Wpedantic -Werror)
  target_compile_definitions(test_transport_profile PRIVATE
    SENTRY_CURRENT_PROFILE_PATH="${CMAKE_CURRENT_SOURCE_DIR}/../../navigation/hero2025_nav_bringup/config/robot_profiles/sentry27.yaml")

  ament_add_gtest(test_posix_identity test/test_posix_identity.cpp)
  target_link_libraries(test_posix_identity ${PROJECT_NAME}_transport util)
  target_compile_options(test_posix_identity PRIVATE -Wall -Wextra -Wpedantic -Werror)

  ament_add_gtest(test_bridge_core test/test_bridge_core.cpp)
  target_link_libraries(test_bridge_core ${PROJECT_NAME}_transport)
  target_compile_options(test_bridge_core PRIVATE -Wall -Wextra -Wpedantic -Werror)
  target_compile_definitions(test_bridge_core PRIVATE
    SENTRY_TEST_FIXTURE_PATH="${CMAKE_CURRENT_SOURCE_DIR}/test/fixtures/mcu_golden_frames.bin")

  ament_add_gtest(test_bridge_mapping test/test_bridge_mapping.cpp)
  target_link_libraries(test_bridge_mapping ${PROJECT_NAME}_transport)
  target_compile_options(test_bridge_mapping PRIVATE -Wall -Wextra -Wpedantic -Werror)
  target_compile_definitions(test_bridge_mapping PRIVATE
    SENTRY_TEST_FIXTURE_PATH="${CMAKE_CURRENT_SOURCE_DIR}/test/fixtures/mcu_golden_frames.bin")

  ament_add_gtest(test_hardware_bridge_pty test/test_hardware_bridge_pty.cpp)
  target_link_libraries(test_hardware_bridge_pty ${PROJECT_NAME}_node util)
  ament_target_dependencies(test_hardware_bridge_pty diagnostic_msgs geometry_msgs rclcpp)
  target_compile_options(test_hardware_bridge_pty PRIVATE -Wall -Wextra -Wpedantic -Werror)
  target_compile_definitions(test_hardware_bridge_pty PRIVATE
    SENTRY_TEST_FIXTURE_PATH="${CMAKE_CURRENT_SOURCE_DIR}/test/fixtures/mcu_golden_frames.bin")

  ament_add_gtest(test_shm_protocol test/test_shm_protocol.cpp)
  target_link_libraries(test_shm_protocol ${PROJECT_NAME}_transport rt pthread)
  target_compile_options(test_shm_protocol PRIVATE -Wall -Wextra -Wpedantic -Werror)

  ament_add_gtest(test_hardware_bridge_shm_pty test/test_hardware_bridge_shm_pty.cpp)
  target_link_libraries(test_hardware_bridge_shm_pty ${PROJECT_NAME}_node util rt)
  ament_target_dependencies(test_hardware_bridge_shm_pty rclcpp)
  target_compile_options(test_hardware_bridge_shm_pty PRIVATE -Wall -Wextra -Wpedantic -Werror)
  target_compile_definitions(test_hardware_bridge_shm_pty PRIVATE
    SENTRY_TEST_FIXTURE_PATH="${CMAKE_CURRENT_SOURCE_DIR}/test/fixtures/mcu_golden_frames.bin")

  find_package(auto_aim_interfaces REQUIRED)
  find_package(rm_decision_interfaces REQUIRED)
  find_package(tf2 REQUIRED)
  find_package(tf2_msgs REQUIRED)
  find_package(visualization_msgs REQUIRED)
  ament_add_gtest(test_hardware_bridge_interfaces_pty
    test/test_hardware_bridge_interfaces_pty.cpp)
  target_link_libraries(test_hardware_bridge_interfaces_pty ${PROJECT_NAME}_node util)
  ament_target_dependencies(test_hardware_bridge_interfaces_pty
    auto_aim_interfaces rm_decision_interfaces visualization_msgs tf2 tf2_msgs
    diagnostic_msgs geometry_msgs rclcpp)
  target_compile_options(test_hardware_bridge_interfaces_pty PRIVATE
    -Wall -Wextra -Wpedantic -Werror)
  target_compile_definitions(test_hardware_bridge_interfaces_pty PRIVATE
    SENTRY_TEST_FIXTURE_PATH="${CMAKE_CURRENT_SOURCE_DIR}/test/fixtures/mcu_golden_frames.bin")

  ament_add_gtest(test_runtime_source_contract test/test_runtime_source_contract.cpp)
  target_compile_options(test_runtime_source_contract PRIVATE -Wall -Wextra -Wpedantic -Werror)
  target_compile_definitions(test_runtime_source_contract PRIVATE
    SENTRY_PACKAGE_SOURCE_PATH="${CMAKE_CURRENT_SOURCE_DIR}"
    SENTRY_LAUNCH_MODES_PATH="${CMAKE_CURRENT_SOURCE_DIR}/../../navigation/hero2025_nav_bringup/config/contracts/launch_modes.yaml")
endif()

ament_package()
