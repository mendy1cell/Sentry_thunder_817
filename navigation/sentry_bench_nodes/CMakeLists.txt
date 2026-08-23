cmake_minimum_required(VERSION 3.16)
project(sentry_bench_nodes LANGUAGES CXX)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(nav_msgs REQUIRED)

add_executable(test_command_source src/test_command_source.cpp)
ament_target_dependencies(test_command_source rclcpp geometry_msgs)
target_compile_options(test_command_source PRIVATE -Wall -Wextra -Wpedantic -Werror)

add_executable(replay_source src/replay_source.cpp)
ament_target_dependencies(replay_source rclcpp sensor_msgs)
target_compile_options(replay_source PRIVATE -Wall -Wextra -Wpedantic -Werror)

add_executable(bench_reference_source src/bench_reference_source.cpp)
ament_target_dependencies(bench_reference_source rclcpp geometry_msgs nav_msgs)
target_compile_options(bench_reference_source PRIVATE -Wall -Wextra -Wpedantic -Werror)

add_executable(nav_cmd_relay src/nav_cmd_relay.cpp)
ament_target_dependencies(nav_cmd_relay rclcpp geometry_msgs)
target_compile_options(nav_cmd_relay PRIVATE -Wall -Wextra -Wpedantic -Werror)

install(TARGETS test_command_source replay_source bench_reference_source nav_cmd_relay
  RUNTIME DESTINATION lib/${PROJECT_NAME})

ament_package()
