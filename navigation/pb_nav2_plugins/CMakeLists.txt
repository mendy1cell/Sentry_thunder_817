cmake_minimum_required(VERSION 3.5)
project(pb_nav2_plugins)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

## By adding -Wall and -Werror, the compiler does not ignore warnings anymore,
## enforcing cleaner code.
add_definitions(-Wall -Werror)

## Export compile commands for clangd
set(CMAKE_EXPORT_COMPILE_COMMANDS ON)

find_package(ament_cmake_auto REQUIRED)
ament_auto_find_build_dependencies()

ament_auto_add_library(pb_back_up_frees_space_behavior SHARED
  src/behaviors/back_up_free_space.cpp
)

ament_auto_add_library(layers SHARED
  src/layers/intensity_voxel_layer.cpp
)

ament_auto_add_library(pb_is_stuck_condition_bt_node SHARED
  src/bt_nodes/is_stuck_condition.cpp
)
target_compile_definitions(pb_is_stuck_condition_bt_node PRIVATE BT_PLUGIN_EXPORT)

ament_auto_add_library(pb_is_path_valid_debounced_bt_node SHARED
  src/bt_nodes/is_path_valid_debounced.cpp
)
target_compile_definitions(pb_is_path_valid_debounced_bt_node PRIVATE BT_PLUGIN_EXPORT)

ament_auto_add_library(pb_snap_goal_once_bt_node SHARED
  src/bt_nodes/snap_goal_once.cpp
)
target_compile_definitions(pb_snap_goal_once_bt_node PRIVATE BT_PLUGIN_EXPORT)

find_package(interfaces REQUIRED)
ament_auto_add_library(pb_is_trajectory_still_good_bt_node SHARED
  src/bt_nodes/is_trajectory_still_good.cpp
)
target_compile_definitions(pb_is_trajectory_still_good_bt_node PRIVATE BT_PLUGIN_EXPORT)

if(BUILD_TESTING)
set(ament_cmake_clang_format_CONFIG_FILE "${CMAKE_SOURCE_DIR}/.clang-format")
find_package(ament_lint_auto REQUIRED)
  list(APPEND AMENT_LINT_AUTO_EXCLUDE
    ament_cmake_uncrustify
    ament_cmake_flake8
  )
  ament_lint_auto_find_test_dependencies()

  find_package(ament_cmake_gtest REQUIRED)
  find_package(Eigen3 REQUIRED)

  # Unit test for the map->body frame rotation used by BackUpFreeSpace.
  # rotateMapDirToBody is an inline free function in the header, so the test
  # only needs the header's include path and its transitive dependencies.
  ament_add_gtest(test_back_up_free_space_math test/test_back_up_free_space_math.cpp)
  target_include_directories(test_back_up_free_space_math PRIVATE include)
  ament_target_dependencies(test_back_up_free_space_math
    rclcpp
    rclcpp_action
    rclcpp_lifecycle
    nav2_behavior_tree
    nav2_util
    nav2_msgs
    nav_msgs
    tf2
    tf2_geometry_msgs
    geometry_msgs
    nav2_core
    nav2_costmap_2d
    nav2_behaviors
    pluginlib
    tf2_ros
    OpenCV
    Eigen3
  )

  # Pure logic for IsPathValidDebounced / SnapGoalOnce (header-only, no ROS graph).
  ament_add_gtest(test_path_validity_logic test/test_path_validity_logic.cpp)
  target_include_directories(test_path_validity_logic PRIVATE include)
  ament_target_dependencies(test_path_validity_logic geometry_msgs)

  ament_add_gtest(test_goal_snap_logic test/test_goal_snap_logic.cpp)
  target_include_directories(test_goal_snap_logic PRIVATE include)

  ament_add_gtest(test_costmap_conversion test/test_costmap_conversion.cpp)
  target_include_directories(test_costmap_conversion PRIVATE include)
  ament_target_dependencies(test_costmap_conversion nav2_msgs)

  ament_add_gtest(test_trajectory_check_logic test/test_trajectory_check_logic.cpp)
  target_include_directories(test_trajectory_check_logic PRIVATE include)

  # Structural check that the nav BT XMLs only use registered node IDs.
  find_package(ament_index_cpp REQUIRED)
  find_package(behaviortree_cpp REQUIRED)
  # The stock nav2 BT plugin libs are built against the system behaviortree_cpp;
  # an overlay copy of behaviortree_cpp would shadow it and crash on load, so put
  # the system lib dir first for this test.
  find_package(nav2_behavior_tree REQUIRED)
  get_filename_component(PB_SYSTEM_ROS_LIB "${nav2_behavior_tree_DIR}/../../../lib" ABSOLUTE)
  ament_add_gtest(test_bt_tree_loads test/test_bt_tree_loads.cpp
    ENV "LD_LIBRARY_PATH=${PB_SYSTEM_ROS_LIB}:$ENV{LD_LIBRARY_PATH}")
  target_include_directories(test_bt_tree_loads PRIVATE include)
  target_compile_definitions(test_bt_tree_loads PRIVATE
    "PB_BT_XML_DIR=\"${CMAKE_CURRENT_SOURCE_DIR}/../hero2025_nav_bringup/behavior_trees\""
    "PB_BT_LIB_STUCK=\"$<TARGET_FILE:pb_is_stuck_condition_bt_node>\""
    "PB_BT_LIB_PATH_VALID=\"$<TARGET_FILE:pb_is_path_valid_debounced_bt_node>\""
    "PB_BT_LIB_SNAP=\"$<TARGET_FILE:pb_snap_goal_once_bt_node>\""
    "PB_BT_LIB_TRAJ_GOOD=\"$<TARGET_FILE:pb_is_trajectory_still_good_bt_node>\"")
  ament_target_dependencies(test_bt_tree_loads ament_index_cpp behaviortree_cpp)
  add_dependencies(test_bt_tree_loads pb_is_stuck_condition_bt_node
    pb_is_path_valid_debounced_bt_node pb_snap_goal_once_bt_node
    pb_is_trajectory_still_good_bt_node)
endif()

pluginlib_export_plugin_description_file(nav2_core behavior_plugin.xml)
pluginlib_export_plugin_description_file(nav2_costmap_2d costmap_plugins.xml)

ament_auto_package()
