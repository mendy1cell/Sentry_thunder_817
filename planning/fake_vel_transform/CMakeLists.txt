cmake_minimum_required(VERSION 3.16)
project(fake_vel_transform VERSION 1.3.2 LANGUAGES CXX)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)
set(CMAKE_EXPORT_COMPILE_COMMANDS ON)

find_package(ament_cmake REQUIRED)
find_package(example_interfaces REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(rclcpp REQUIRED)
find_package(rclcpp_components REQUIRED)
find_package(yaml_cpp_vendor REQUIRED)
find_package(yaml-cpp REQUIRED)

add_library(${PROJECT_NAME}_core src/velocity_transform_core.cpp)
set_target_properties(${PROJECT_NAME}_core PROPERTIES POSITION_INDEPENDENT_CODE ON)
target_include_directories(${PROJECT_NAME}_core PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>)
target_compile_options(${PROJECT_NAME}_core PRIVATE
  -Wall -Wextra -Wpedantic -Werror)

add_library(${PROJECT_NAME}_config
  src/profile_config.cpp
  src/profile_numeric.cpp
  src/profile_yaml.cpp
  src/single_instance_lock.cpp)
set_target_properties(${PROJECT_NAME}_config PROPERTIES POSITION_INDEPENDENT_CODE ON)
target_include_directories(${PROJECT_NAME}_config PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>)
target_link_libraries(${PROJECT_NAME}_config PUBLIC ${PROJECT_NAME}_core yaml-cpp)
target_compile_options(${PROJECT_NAME}_config PRIVATE
  -Wall -Wextra -Wpedantic -Werror)

add_library(${PROJECT_NAME}_component SHARED
  src/fake_vel_transform.cpp
  src/node_config.cpp)
target_include_directories(${PROJECT_NAME}_component PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>)
target_link_libraries(${PROJECT_NAME}_component ${PROJECT_NAME}_config)
ament_target_dependencies(${PROJECT_NAME}_component
  example_interfaces geometry_msgs nav_msgs rclcpp rclcpp_components)
target_compile_options(${PROJECT_NAME}_component PRIVATE
  -Wall -Wextra -Wpedantic -Werror)
rclcpp_components_register_nodes(${PROJECT_NAME}_component
  "fake_vel_transform::FakeVelTransformNode")

add_executable(fake_vel_transform_node src/main.cpp)
target_link_libraries(fake_vel_transform_node ${PROJECT_NAME}_component)
ament_target_dependencies(fake_vel_transform_node rclcpp)
target_compile_options(fake_vel_transform_node PRIVATE
  -Wall -Wextra -Wpedantic -Werror)

install(TARGETS
  ${PROJECT_NAME}_core
  ${PROJECT_NAME}_config
  ${PROJECT_NAME}_component
  ARCHIVE DESTINATION lib
  LIBRARY DESTINATION lib
  RUNTIME DESTINATION bin)
install(TARGETS fake_vel_transform_node
  RUNTIME DESTINATION lib/${PROJECT_NAME})
install(DIRECTORY include/ DESTINATION include)
install(DIRECTORY config launch DESTINATION share/${PROJECT_NAME})
install(FILES README.md SOURCE.md SOURCE_IMPORTS.json
  DESTINATION share/${PROJECT_NAME})

if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)

  ament_add_gtest(test_core_rotation test/test_core_rotation.cpp)
  target_link_libraries(test_core_rotation ${PROJECT_NAME}_core)
  target_compile_options(test_core_rotation PRIVATE -Wall -Wextra -Wpedantic -Werror)

  ament_add_gtest(test_core_safety test/test_core_safety.cpp)
  target_link_libraries(test_core_safety ${PROJECT_NAME}_core)
  target_compile_options(test_core_safety PRIVATE -Wall -Wextra -Wpedantic -Werror)

  ament_add_gtest(test_profile test/test_profile.cpp)
  target_link_libraries(test_profile ${PROJECT_NAME}_config)
  target_compile_options(test_profile PRIVATE -Wall -Wextra -Wpedantic -Werror)
  target_compile_definitions(test_profile PRIVATE
    FAKE_VEL_CURRENT_PROFILE_PATH="${CMAKE_CURRENT_SOURCE_DIR}/../hero2025_nav_bringup/config/robot_profiles/sentry27.yaml")

  ament_add_gtest(test_single_instance_lock test/test_single_instance_lock.cpp)
  target_link_libraries(test_single_instance_lock ${PROJECT_NAME}_config)
  target_include_directories(test_single_instance_lock PRIVATE
    ${CMAKE_CURRENT_SOURCE_DIR}/src)
  target_compile_options(test_single_instance_lock PRIVATE
    -Wall -Wextra -Wpedantic -Werror)

  ament_add_gtest(test_node_graph test/test_node_graph.cpp)
  target_link_libraries(test_node_graph ${PROJECT_NAME}_component)
  ament_target_dependencies(test_node_graph
    example_interfaces geometry_msgs nav_msgs rclcpp)
  target_compile_options(test_node_graph PRIVATE
    -Wall -Wextra -Wpedantic -Werror)
  target_compile_definitions(test_node_graph PRIVATE
    FAKE_VEL_CURRENT_PROFILE_PATH="${CMAKE_CURRENT_SOURCE_DIR}/../hero2025_nav_bringup/config/robot_profiles/sentry27.yaml")

  ament_add_gtest(test_node_periodic_zero test/test_node_periodic_zero.cpp)
  ament_target_dependencies(test_node_periodic_zero
    example_interfaces geometry_msgs nav_msgs rclcpp)
  target_compile_options(test_node_periodic_zero PRIVATE
    -Wall -Wextra -Wpedantic -Werror)
  target_compile_definitions(test_node_periodic_zero PRIVATE
    FAKE_VEL_NODE_EXECUTABLE="$<TARGET_FILE:fake_vel_transform_node>")

  ament_add_gtest(test_node_delivery_metrics test/test_node_delivery_metrics.cpp)
  ament_target_dependencies(test_node_delivery_metrics geometry_msgs rclcpp)
  target_compile_options(test_node_delivery_metrics PRIVATE
    -Wall -Wextra -Wpedantic -Werror)
  target_compile_definitions(test_node_delivery_metrics PRIVATE
    FAKE_VEL_NODE_EXECUTABLE="$<TARGET_FILE:fake_vel_transform_node>")

  add_library(${PROJECT_NAME}_timing_component SHARED
    src/fake_vel_transform.cpp
    src/node_config.cpp)
  target_include_directories(${PROJECT_NAME}_timing_component
    PUBLIC $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
    PRIVATE
      ${CMAKE_CURRENT_SOURCE_DIR}/src
      ${CMAKE_CURRENT_SOURCE_DIR}/test)
  target_link_libraries(${PROJECT_NAME}_timing_component
    ${PROJECT_NAME}_config)
  ament_target_dependencies(${PROJECT_NAME}_timing_component
    example_interfaces geometry_msgs nav_msgs rclcpp rclcpp_components)
  target_compile_definitions(${PROJECT_NAME}_timing_component PRIVATE
    FAKE_VEL_TRANSFORM_TEST_TIMING)
  target_compile_options(${PROJECT_NAME}_timing_component PRIVATE
    -Wall -Wextra -Wpedantic -Werror)

  ament_add_gtest(test_node_stale_timing test/test_node_stale_timing.cpp)
  target_include_directories(test_node_stale_timing PRIVATE
    ${CMAKE_CURRENT_SOURCE_DIR}/test)
  target_link_libraries(test_node_stale_timing
    ${PROJECT_NAME}_timing_component)
  ament_target_dependencies(test_node_stale_timing
    geometry_msgs nav_msgs rclcpp)
  target_compile_options(test_node_stale_timing PRIVATE
    -Wall -Wextra -Wpedantic -Werror)

  ament_add_gtest(test_source_contract test/test_source_contract.cpp)
  target_link_libraries(test_source_contract yaml-cpp)
  target_compile_options(test_source_contract PRIVATE -Wall -Wextra -Wpedantic -Werror)
  target_compile_definitions(test_source_contract PRIVATE
    FAKE_VEL_PACKAGE_SOURCE_PATH="${CMAKE_CURRENT_SOURCE_DIR}"
    FAKE_VEL_CONTROL_CONTRACT_PATH="${CMAKE_CURRENT_SOURCE_DIR}/../hero2025_nav_bringup/config/contracts/control.yaml")

  set_tests_properties(
    test_single_instance_lock
    test_node_graph
    test_node_periodic_zero
    test_node_delivery_metrics
    test_node_stale_timing
    PROPERTIES
      RESOURCE_LOCK fake_vel_transform_owner
      RUN_SERIAL TRUE)
endif()

ament_package()
