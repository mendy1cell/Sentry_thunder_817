cmake_minimum_required(VERSION 3.11)
project(small_gicp_relocalization)

## Use C++17
set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

## By adding -Wall and -Werror, the compiler does not ignore warnings anymore,
## enforcing cleaner code.
# add_definitions(-Wall -Werror)

## Export compile commands for clangd
set(CMAKE_EXPORT_COMPILE_COMMANDS ON)

#######################
## Find dependencies ##
#######################

find_package(ament_cmake_auto REQUIRED)
find_package(OpenMP REQUIRED)
ament_auto_find_build_dependencies()

# Vendored small_gicp (upstream koide3/small_gicp @ 8a2d373, MIT) replaces
# the upstream FetchContent so the build never needs network access.
set(BUILD_TESTS OFF CACHE BOOL "" FORCE)
set(BUILD_EXAMPLES OFF CACHE BOOL "" FORCE)
set(BUILD_BENCHMARKS OFF CACHE BOOL "" FORCE)
set(BUILD_PYTHON_BINDINGS OFF CACHE BOOL "" FORCE)
add_subdirectory("${CMAKE_CURRENT_SOURCE_DIR}/../thirdparty/small_gicp" "${CMAKE_CURRENT_BINARY_DIR}/thirdparty_small_gicp" EXCLUDE_FROM_ALL)

###########
## Build ##
###########

ament_auto_add_library(${PROJECT_NAME} SHARED
  DIRECTORY src
)

target_link_libraries(${PROJECT_NAME} OpenMP::OpenMP_CXX small_gicp)

rclcpp_components_register_node(${PROJECT_NAME}
  PLUGIN small_gicp_relocalization::SmallGicpRelocalizationNode
  EXECUTABLE ${PROJECT_NAME}_node
)

# Offline map bundle generator (global relocalization building block). It has
# a main(), so it lives in tools/ (src/*.cpp is globbed into the library).
add_executable(build_map_bundle tools/build_map_bundle.cpp)
target_include_directories(build_map_bundle PRIVATE include tools)
target_link_libraries(build_map_bundle ${PROJECT_NAME})
ament_target_dependencies(build_map_bundle Eigen3 PCL)
install(TARGETS build_map_bundle DESTINATION lib/${PROJECT_NAME})

# On-site map preparation (Phase 3A): raw LIO map -> leveled prior.pcd + bundle.
# Shares the option parsing with build_map_bundle (tools/bundle_cli.hpp).
add_executable(prepare_map tools/prepare_map.cpp)
target_include_directories(prepare_map PRIVATE include tools)
target_link_libraries(prepare_map ${PROJECT_NAME})
ament_target_dependencies(prepare_map Eigen3 PCL)
install(TARGETS prepare_map DESTINATION lib/${PROJECT_NAME})
# One command for the adaptation session: save_map service + prepare_map.
install(PROGRAMS tools/onsite_map.sh DESTINATION lib/${PROJECT_NAME} RENAME onsite_map)

#############
## Testing ##
#############

if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)
  ament_add_gtest(test_ground_constraint
    test/test_ground_constraint.cpp
    src/ground_constraint.cpp
  )
  target_include_directories(test_ground_constraint PRIVATE include)
  ament_target_dependencies(test_ground_constraint Eigen3)
  ament_add_gtest(test_ground_planarity
    test/test_ground_planarity.cpp
    src/ground_planarity.cpp
  )
  target_include_directories(test_ground_planarity PRIVATE include)
  ament_target_dependencies(test_ground_planarity Eigen3)
  ament_add_gtest(test_initial_guess
    test/test_initial_guess.cpp
    src/initial_guess.cpp
    src/ground_constraint.cpp
  )
  target_include_directories(test_initial_guess PRIVATE include)
  ament_target_dependencies(test_initial_guess Eigen3)
  ament_add_gtest(test_prior_map_transform
    test/test_prior_map_transform.cpp
    src/prior_map_transform.cpp
  )
  target_include_directories(test_prior_map_transform PRIVATE include)
  ament_target_dependencies(test_prior_map_transform Eigen3 PCL)
  ament_add_gtest(test_spawn_prior
    test/test_spawn_prior.cpp
    src/spawn_prior.cpp
  )
  target_include_directories(test_spawn_prior PRIVATE include)
  ament_target_dependencies(test_spawn_prior Eigen3)
  ament_add_gtest(test_pose2
    test/test_pose2.cpp
    src/pose2.cpp
  )
  target_include_directories(test_pose2 PRIVATE include)
  ament_target_dependencies(test_pose2 Eigen3)
  ament_add_gtest(test_observability
    test/test_observability.cpp
    src/observability.cpp
    src/pose2.cpp
  )
  target_include_directories(test_observability PRIVATE include)
  ament_target_dependencies(test_observability Eigen3)
  ament_add_gtest(test_map_odom_estimator
    test/test_map_odom_estimator.cpp
    src/map_odom_estimator.cpp
    src/pose2.cpp
  )
  target_include_directories(test_map_odom_estimator PRIVATE include)
  ament_target_dependencies(test_map_odom_estimator Eigen3)
  ament_add_gtest(test_localization_state_machine
    test/test_localization_state_machine.cpp
    src/localization_state_machine.cpp
    src/pose2.cpp
  )
  target_include_directories(test_localization_state_machine PRIVATE include)
  ament_target_dependencies(test_localization_state_machine Eigen3)
  ament_add_gtest(test_lio_health
    test/test_lio_health.cpp
    src/lio_health.cpp
    src/pose2.cpp
  )
  target_include_directories(test_lio_health PRIVATE include)
  ament_target_dependencies(test_lio_health Eigen3)
  # Global relocalization building blocks (Scan Context descriptors, map
  # bundle, candidate search, offline bundle generation). Pure code, no rclcpp.
  ament_add_gtest(test_scan_context
    test/test_scan_context.cpp
    src/scan_context.cpp
    src/pose2.cpp
  )
  target_include_directories(test_scan_context PRIVATE include)
  ament_target_dependencies(test_scan_context Eigen3)
  ament_add_gtest(test_map_bundle
    test/test_map_bundle.cpp
    src/map_bundle.cpp
    src/scan_context.cpp
    src/pose2.cpp
  )
  target_include_directories(test_map_bundle PRIVATE include)
  ament_target_dependencies(test_map_bundle Eigen3)
  ament_add_gtest(test_descriptor_search
    test/test_descriptor_search.cpp
    src/descriptor_search.cpp
    src/bundle_builder.cpp
    src/map_bundle.cpp
    src/scan_context.cpp
    src/pose2.cpp
    TIMEOUT 300
  )
  target_include_directories(test_descriptor_search PRIVATE include)
  target_link_libraries(test_descriptor_search OpenMP::OpenMP_CXX)
  ament_target_dependencies(test_descriptor_search Eigen3)
  ament_add_gtest(test_global_reloc
    test/test_global_reloc.cpp
    src/global_reloc.cpp
    src/descriptor_search.cpp
    src/bundle_builder.cpp
    src/map_bundle.cpp
    src/scan_context.cpp
    src/pose2.cpp
  )
  target_include_directories(test_global_reloc PRIVATE include)
  target_link_libraries(test_global_reloc OpenMP::OpenMP_CXX)
  ament_target_dependencies(test_global_reloc Eigen3)
  # Self map (Phase 3B): keyframe / voxel map builder for a match without a prior map.
  ament_add_gtest(test_self_map
    test/test_self_map.cpp
    src/self_map.cpp
    src/global_reloc.cpp
    src/descriptor_search.cpp
    src/bundle_builder.cpp
    src/map_bundle.cpp
    src/scan_context.cpp
    src/pose2.cpp
    TIMEOUT 300
  )
  target_include_directories(test_self_map PRIVATE include)
  target_link_libraries(test_self_map OpenMP::OpenMP_CXX)
  ament_target_dependencies(test_self_map Eigen3)
  # Registration target construction (prior map load and self map rebuild).
  ament_add_gtest(test_gicp_target
    test/test_gicp_target.cpp
  )
  target_include_directories(test_gicp_target PRIVATE include)
  target_link_libraries(test_gicp_target ${PROJECT_NAME})
  ament_target_dependencies(test_gicp_target Eigen3 PCL)
  # Runs the installed-layout executable on a synthetic PCD.
  ament_add_gtest(test_build_map_bundle_tool
    test/test_build_map_bundle_tool.cpp
    src/map_bundle.cpp
    src/scan_context.cpp
    src/pose2.cpp
  )
  target_include_directories(test_build_map_bundle_tool PRIVATE include)
  target_compile_definitions(test_build_map_bundle_tool PRIVATE
    BUILD_MAP_BUNDLE_EXE="$<TARGET_FILE:build_map_bundle>")
  add_dependencies(test_build_map_bundle_tool build_map_bundle)
  ament_target_dependencies(test_build_map_bundle_tool Eigen3 PCL)
  # On-site map preparation (floor leveling, outlier filter, alignment).
  ament_add_gtest(test_map_preparation
    test/test_map_preparation.cpp
    src/map_preparation.cpp
    src/bundle_builder.cpp
    src/map_bundle.cpp
    src/scan_context.cpp
    src/pose2.cpp
    TIMEOUT 300
  )
  target_include_directories(test_map_preparation PRIVATE include)
  target_link_libraries(test_map_preparation OpenMP::OpenMP_CXX)
  ament_target_dependencies(test_map_preparation Eigen3)
  # Runs prepare_map and onsite_map.sh (with a fake ros2) on a synthetic tilted PCD.
  ament_add_gtest(test_prepare_map_tool
    test/test_prepare_map_tool.cpp
    src/map_preparation.cpp
    src/bundle_builder.cpp
    src/map_bundle.cpp
    src/scan_context.cpp
    src/pose2.cpp
    TIMEOUT 300
  )
  target_include_directories(test_prepare_map_tool PRIVATE include)
  target_link_libraries(test_prepare_map_tool OpenMP::OpenMP_CXX)
  target_compile_definitions(test_prepare_map_tool PRIVATE
    PREPARE_MAP_EXE="$<TARGET_FILE:prepare_map>"
    ONSITE_MAP_SCRIPT="${CMAKE_CURRENT_SOURCE_DIR}/tools/onsite_map.sh")
  add_dependencies(test_prepare_map_tool prepare_map)
  ament_target_dependencies(test_prepare_map_tool Eigen3 PCL)
  # Node-level regression tests: run the real node against a synthetic map.
  # Own ROS_DOMAIN_ID: this node test publishes /localization/odometry and TF,
  # which other packages' node tests also use when colcon runs them in parallel.
  find_package(ament_cmake_ros REQUIRED)
  ament_add_ros_isolated_gtest(test_relocalization_node
    test/test_relocalization_node.cpp
    TIMEOUT 600
  )
  target_include_directories(test_relocalization_node PRIVATE include)
  target_link_libraries(test_relocalization_node ${PROJECT_NAME})
  ament_target_dependencies(test_relocalization_node
    rclcpp sensor_msgs geometry_msgs nav_msgs std_msgs std_srvs tf2_eigen tf2_ros pcl_conversions
    thunder_interfaces)
  # Upstream repo style (copyright headers differ, no repo clang configs):
  # keep the verbatim import un-linted; the gtests above remain the gate.
  list(APPEND AMENT_LINT_AUTO_EXCLUDE
    ament_cmake_copyright
    ament_cmake_clang_format
    ament_cmake_clang_tidy
    ament_cmake_uncrustify
    ament_cmake_cpplint
    ament_cmake_flake8
    ament_cmake_black
  )
  find_package(ament_lint_auto REQUIRED)
  ament_lint_auto_find_test_dependencies()
endif()

#############
## Install ##
#############

ament_auto_package(
  USE_SCOPED_HEADER_INSTALL_DIR
  INSTALL_TO_SHARE
  launch
  config
)
