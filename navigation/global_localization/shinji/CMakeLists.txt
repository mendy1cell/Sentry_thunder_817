cmake_minimum_required(VERSION 3.8)
project(shinji VERSION 1.0.0 LANGUAGES CXX)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)
if(NOT CMAKE_BUILD_TYPE)
  set(CMAKE_BUILD_TYPE Release CACHE STRING "Build type" FORCE)
endif()

option(USE_UNORDERED_DENSE "Use ankerl::unordered_dense container" ON)
option(SMALL_GICP_STD_PTR "Use std::shared_ptr in small_gicp" ON)

find_package(Eigen3 REQUIRED)
find_package(Boost REQUIRED COMPONENTS container)
if(NOT TARGET MPI::MPI_C)
  add_library(MPI::MPI_C INTERFACE IMPORTED GLOBAL)
endif()
find_package(PCL REQUIRED COMPONENTS common io filters features kdtree search)
find_package(spdlog REQUIRED)
find_package(OpenMP)

if(OpenMP_CXX_FOUND)
  message(STATUS "OpenMP found, enabling parallelization")
else()
  message(WARNING "OpenMP not found.")
endif()

if(USE_UNORDERED_DENSE)
  add_definitions(-DUSE_UNORDERED_DENSE)
  message(STATUS "Using ankerl::unordered_dense container")
endif()

if(SMALL_GICP_STD_PTR)
  add_definitions(-DSMALL_GICP_STD_PTR)
  message(STATUS "Using std::shared_ptr in small_gicp")
endif()

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(rclcpp_components REQUIRED)
find_package(tf2_ros REQUIRED)
find_package(pcl_conversions REQUIRED)
find_package(std_srvs REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)

set(TEASER_CACHE_DIR "${CMAKE_CURRENT_SOURCE_DIR}/thirdparty/teaserpp")
set(TEASER_LIB_DIR "${TEASER_CACHE_DIR}/build/devel/lib")
set(TEASER_LIBRARIES
  ${TEASER_LIB_DIR}/libpmc.so
  ${TEASER_LIB_DIR}/libteaser_features.so
  ${TEASER_LIB_DIR}/libteaser_io.so
  ${TEASER_LIB_DIR}/libteaser_registration.so
)

set(CMAKE_BUILD_RPATH "${TEASER_LIB_DIR}")
set(CMAKE_INSTALL_RPATH "$ORIGIN")

add_library(shinji_core SHARED
  src/shinji/config_server.cpp
  src/shinji/globalmap_server.cpp
  src/shinji/logging.cpp
  src/shinji/matching_cost_evaluater.cpp
  src/shinji/shinji.cpp
  src/shinji/static_point_extractor.cpp
  src/shinji/utility.cpp
)
target_include_directories(shinji_core PUBLIC
  ${CMAKE_CURRENT_SOURCE_DIR}/include
  ${CMAKE_CURRENT_SOURCE_DIR}/thirdparty
  ${CMAKE_CURRENT_SOURCE_DIR}/thirdparty/teaserpp/teaser/include
  ${PCL_INCLUDE_DIRS}
)
target_link_libraries(shinji_core PUBLIC
  ${TEASER_LIBRARIES}
  Eigen3::Eigen
  Boost::container
  ${PCL_LIBRARIES}
  spdlog::spdlog
)
if(OpenMP_CXX_FOUND)
  target_link_libraries(shinji_core PUBLIC OpenMP::OpenMP_CXX)
endif()

# ── shinji_node: ROS2 component ────────────────────────
set_target_properties(shinji_core PROPERTIES
  BUILD_RPATH "${TEASER_LIB_DIR}"
  INSTALL_RPATH "$ORIGIN"
)

add_library(shinji_node SHARED
  src/shinji_node.cpp
)
target_include_directories(shinji_node PUBLIC
  ${CMAKE_CURRENT_SOURCE_DIR}/include
)
target_compile_features(shinji_node PUBLIC cxx_std_20)
set_target_properties(shinji_node PROPERTIES
  BUILD_RPATH "${TEASER_LIB_DIR}"
  INSTALL_RPATH "$ORIGIN"
)

target_link_libraries(shinji_node
  shinji_core
)
ament_target_dependencies(shinji_node
  rclcpp
  rclcpp_components
  tf2_ros
  pcl_conversions
  std_srvs
  sensor_msgs
  geometry_msgs
)

rclcpp_components_register_node(shinji_node
  PLUGIN "shinji::ShinjiNode"
  EXECUTABLE shinji_node_exe
)

add_executable(shinji_fpfh_fixture src/shinji_fpfh_fixture.cpp)
target_link_libraries(shinji_fpfh_fixture shinji_core)

# ── Install rules ──────────────────────────────────────
install(TARGETS shinji_core shinji_node shinji_node_exe shinji_fpfh_fixture
  ARCHIVE DESTINATION lib
  LIBRARY DESTINATION lib
  RUNTIME DESTINATION lib/shinji
)

install(DIRECTORY include/
  DESTINATION include
)

install(DIRECTORY config/
  DESTINATION share/shinji/config
)

install(DIRECTORY launch/
  DESTINATION share/shinji/launch
)

if(BUILD_TESTING)
  find_package(ament_lint_auto REQUIRED)
  set(ament_cmake_copyright_FOUND TRUE)
  set(ament_cmake_cpplint_FOUND TRUE)
  set(ament_cmake_uncrustify_FOUND TRUE)
  ament_lint_auto_find_test_dependencies()

  find_package(ament_cmake_gtest REQUIRED)
  ament_add_gtest(test_static_point_extractor test/test_static_point_extractor.cpp)
  target_link_libraries(test_static_point_extractor shinji_core)
  set_tests_properties(test_static_point_extractor PROPERTIES
    ENVIRONMENT "LD_PRELOAD=/lib/x86_64-linux-gnu/libusb-1.0.so.0")

  # Deterministic in-flight hook for shinji_query_test (see include/shinji/
  # shinji.hpp). Dormant unless SHINJI_TEST_QUERY_DELAY_MS is set in the
  # environment; compiled out entirely in non-test builds.
  target_compile_definitions(shinji_core PUBLIC SHINJI_TEST_QUERY_HOOK)

  ament_add_gtest(shinji_query_test test/test_shinji_query.cpp TIMEOUT 120)
  target_link_libraries(shinji_query_test shinji_core shinji_node)
  target_compile_features(shinji_query_test PRIVATE cxx_std_20)
  ament_target_dependencies(shinji_query_test
    rclcpp
    tf2_ros
    pcl_conversions
    std_srvs
    sensor_msgs
    geometry_msgs
  )
  set_tests_properties(shinji_query_test PROPERTIES
    ENVIRONMENT "LD_PRELOAD=/lib/x86_64-linux-gnu/libusb-1.0.so.0;ROS_DOMAIN_ID=71")
endif()

install(DIRECTORY "${TEASER_CACHE_DIR}/build/devel/lib/"
  DESTINATION lib
  FILES_MATCHING
  PATTERN "libteaser*.so*"
  PATTERN "libpmc.so*"
)

ament_package()
