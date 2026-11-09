cmake_minimum_required(VERSION 3.16)
project(small_point_lio LANGUAGES CXX)
# The vendored gtest (gtest_vendor) declares "project(gtest CXX C)" when
# ament_add_gtest pulls its sources into this package's targets; enabling C
# here up front keeps the C language rules available for the generate step
# (without it, CMake 3.28 fails with "CMAKE_C_COMPILE_OBJECT not set").
enable_language(C)

set(CMAKE_CXX_STANDARD 20)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_EXPORT_COMPILE_COMMANDS ON)

if(NOT CMAKE_BUILD_TYPE AND NOT CMAKE_CONFIGURATION_TYPES)
    set(CMAKE_BUILD_TYPE "Release" CACHE STRING "Build type" FORCE)
endif()

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(rclcpp_components REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(std_msgs REQUIRED)
find_package(std_srvs REQUIRED)
find_package(visualization_msgs REQUIRED)
find_package(tf2 REQUIRED)
find_package(tf2_ros REQUIRED)
find_package(tf2_geometry_msgs REQUIRED)
find_package(Eigen3 REQUIRED)
find_package(TBB REQUIRED)

option(SENTRY_LIVOX_DRIVER
  "Build the livox CustomMsg lidar adapter (requires livox_ros_driver2)" ON)
if(SENTRY_LIVOX_DRIVER)
  find_package(livox_ros_driver2 REQUIRED)
endif()

configure_file(
    ${CMAKE_CURRENT_SOURCE_DIR}/src/param_deliver.h.in
    ${CMAKE_BINARY_DIR}/src/param_deliver.h
)

set(SMALL_POINT_LIO_SOURCES
    src/lm/estimator.cpp
    src/lm/small_point_lio.cpp
    src/utils/io/pcd_io.cpp
    src/utils/mapping/pcd_mapping.cpp
    3rdparty/liblzf/lzf_c.c
    3rdparty/liblzf/lzf_d.c
)

add_library(${PROJECT_NAME} SHARED
    ${SMALL_POINT_LIO_SOURCES}
    src/lm/small_point_lio_node.cpp
)
ament_target_dependencies(${PROJECT_NAME}
    rclcpp
    rclcpp_components
    sensor_msgs
    geometry_msgs
    nav_msgs
    std_msgs
    std_srvs
    visualization_msgs
    tf2
    tf2_ros
    tf2_geometry_msgs
)
target_link_libraries(${PROJECT_NAME} Eigen3::Eigen TBB::tbb)

target_include_directories(${PROJECT_NAME} PUBLIC
    3rdparty
    src
    $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/src>
    $<BUILD_INTERFACE:${CMAKE_BINARY_DIR}/src>
)

if(SENTRY_LIVOX_DRIVER)
  target_compile_definitions(${PROJECT_NAME} PUBLIC HAVE_LIVOX_DRIVER=1)
  ament_target_dependencies(${PROJECT_NAME} livox_ros_driver2)
endif()

rclcpp_components_register_nodes(${PROJECT_NAME}
  "rose_nav::SmallPointLioNode"
)

rclcpp_components_register_node(${PROJECT_NAME}
  PLUGIN "rose_nav::SmallPointLioNode"
  EXECUTABLE small_point_lio_node
)

install(TARGETS ${PROJECT_NAME}
  ARCHIVE DESTINATION lib
  LIBRARY DESTINATION lib
  RUNTIME DESTINATION bin
)

install(TARGETS small_point_lio_node
  RUNTIME DESTINATION lib/${PROJECT_NAME}
)

install(DIRECTORY config launch
  DESTINATION share/${PROJECT_NAME}
)

if(BUILD_TESTING)
  find_package(ament_lint_auto REQUIRED)
  ament_lint_auto_find_test_dependencies()

  find_package(ament_cmake_gtest REQUIRED)
  ament_add_gtest(test_reset_concurrency
    test/test_reset_concurrency.cpp
    TIMEOUT 300)
  target_link_libraries(test_reset_concurrency ${PROJECT_NAME})

  ament_add_gtest(test_twist_body_frame test/test_twist_body_frame.cpp)

  ament_add_gtest(test_invalid_return test/test_invalid_return.cpp)
  target_include_directories(test_invalid_return PRIVATE ${CMAKE_CURRENT_SOURCE_DIR}/src)
  target_link_libraries(test_twist_body_frame Eigen3::Eigen)
  ament_target_dependencies(test_reset_concurrency
    rclcpp
    sensor_msgs
    nav_msgs
    std_srvs
    geometry_msgs
    tf2_ros
  )
endif()

ament_package()
