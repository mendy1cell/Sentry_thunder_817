cmake_minimum_required(VERSION 3.8)
project(dog_map)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()
set(CMAKE_EXPORT_COMPILE_COMMANDS ON)
# set(CMAKE_BUILD_TYPE "Debug")
set(CMAKE_BUILD_TYPE "Release")
add_compile_options(-O3)
add_compile_definitions(TBB_DO)
# add_compile_definitions(DEBUG)
# add_compile_definitions(FIX_MAP)
# find dependencies
find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(PCL REQUIRED)
find_package(tf2_ros REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(pcl_conversions REQUIRED)
find_package(pcl_ros REQUIRED)
find_package(OpenCV REQUIRED)
find_package(yaml-cpp REQUIRED)
find_package(TBB REQUIRED)
find_package(rclcpp_components REQUIRED)
include_directories(
  include
)

# Core map code + the process-wide SnapshotRegistry. SHARED on purpose: the
# dog_map component and fast_layer (a separate plugin .so) must resolve the same
# library so the registry's function-local static exists once per process.
add_library(dog_map_core SHARED
  src/occ_map.cpp
  src/static_fix_map.cpp
  src/point_cloud_define.cpp
  src/snapshot_registry.cpp
)
ament_target_dependencies(dog_map_core rclcpp PCL OpenCV)
target_link_libraries(dog_map_core TBB::tbb yaml-cpp)
target_include_directories(dog_map_core PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include/${PROJECT_NAME}>)

# Composable node; rclcpp_components_register_node also generates the
# standalone `dog_map_node` executable (lib/dog_map/dog_map_node).
add_library(dog_map_component SHARED src/node.cpp)
ament_target_dependencies(dog_map_component rclcpp rclcpp_components PCL tf2_ros nav_msgs sensor_msgs pcl_conversions pcl_ros OpenCV)
target_link_libraries(dog_map_component dog_map_core TBB::tbb yaml-cpp)
rclcpp_components_register_node(dog_map_component
  PLUGIN "DogMapNode"
  EXECUTABLE dog_map_node)

install(DIRECTORY include/ DESTINATION include/${PROJECT_NAME})
install(TARGETS dog_map_core dog_map_component
  EXPORT export_dog_map_core
  ARCHIVE DESTINATION lib
  LIBRARY DESTINATION lib
  RUNTIME DESTINATION bin)
ament_export_targets(export_dog_map_core HAS_LIBRARY_TARGET)
ament_export_dependencies(rclcpp PCL OpenCV TBB yaml-cpp)

if(BUILD_TESTING)
  find_package(ament_lint_auto REQUIRED)
  # the following line skips the linter which checks for copyrights
  # comment the line when a copyright and license is added to all source files
  set(ament_cmake_copyright_FOUND TRUE)
  # the following line skips cpplint (only works in a git repo)
  # comment the line when this package is in a git repo and when
  # a copyright and license is added to all source files
  set(ament_cmake_cpplint_FOUND TRUE)
  ament_lint_auto_find_test_dependencies()
  find_package(ament_cmake_gtest REQUIRED)
  ament_add_gtest(test_snapshot_registry test/test_snapshot_registry.cpp)
  target_link_libraries(test_snapshot_registry dog_map_core)
endif()

ament_package()
