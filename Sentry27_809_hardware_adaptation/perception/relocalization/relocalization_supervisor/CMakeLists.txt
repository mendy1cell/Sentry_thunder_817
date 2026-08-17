cmake_minimum_required(VERSION 3.16)
project(relocalization_supervisor LANGUAGES CXX)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(std_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(std_srvs REQUIRED)

add_executable(relocalization_supervisor src/relocalization_supervisor.cpp)
target_include_directories(relocalization_supervisor PRIVATE include)
ament_target_dependencies(relocalization_supervisor rclcpp std_msgs geometry_msgs std_srvs)
target_compile_options(relocalization_supervisor PRIVATE -Wall -Wextra -Wpedantic -Werror)

install(TARGETS relocalization_supervisor
  RUNTIME DESTINATION lib/${PROJECT_NAME})

if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)
  ament_add_gtest(test_supervisor test/test_supervisor.cpp)
  target_include_directories(test_supervisor PRIVATE include)
  target_compile_options(test_supervisor PRIVATE -Wall -Wextra -Wpedantic -Werror)
endif()

ament_package()
