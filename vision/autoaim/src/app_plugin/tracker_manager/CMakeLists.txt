# TrackerManager plugin (T6): ROS-free port of the rm_vision armor_tracker.
#
# Two targets:
#   tracker_core_lib          — algorithm core shared with the ctest suite
#                               (EKF/UKF, 12D tracker, node core, mapping,
#                               PnP seam + transform chain, config loader).
#                               No class_loader / plugin registration inside.
#   tracker_manager_plugin_lib — the REGISTER_PLUGIN("TrackerManager", ...)
#                               thin wrapper. Target name (and therefore the
#                               output libtracker_manager_plugin_lib.so) is
#                               UNCHANGED from the placeholder era.
#
# MUST NOT (plan T6): no tf2 / rclcpp headers anywhere in this directory.

set(TRACKER_MANAGER_PLUGIN_TARGET tracker_manager_plugin_lib)

# OpenCV is found per-directory (imported targets are directory-scoped; the
# top app_plugin/CMakeLists.txt find_package runs AFTER this subdirectory —
# same pattern as detector/).
find_package(OpenCV REQUIRED COMPONENTS core calib3d)

# Ceres — rune curve fitting (curve_fitter, T11). Found per-directory for the
# same directory-scoping reason as OpenCV above.
find_package(Ceres REQUIRED)

add_library(tracker_core_lib SHARED
    src/extended_kalman_filter.cpp
    src/unscented_kalman_filter.cpp
    src/tracker.cpp
    src/armor_solver.cpp
    src/tracker_node_core.cpp
    src/tracker_mapping.cpp
    src/tracker_config.cpp
    src/curve_fitter.cpp
    src/rune_solver.cpp
    src/rune_tf_adapter.cpp)
target_include_directories(tracker_core_lib PUBLIC
    ${CMAKE_CURRENT_SOURCE_DIR}/include
    ${CMAKE_SOURCE_DIR}/src/app_plugin/include)  # plugin_topics.hpp
target_link_libraries(tracker_core_lib PUBLIC
    app_interface_lib        # types (ECSData/ControlSignal/TrackResult...) + time
    google_logger_lib
    config_loader_lib        # ReJson (tracker_config)
    transform_tools_lib      # TF/TFTree (+ Eigen3/Sophus transitively)
    Ceres::ceres             # rune curve fitter (curve_fitter)
    opencv_core opencv_imgproc opencv_calib3d)

add_library(${TRACKER_MANAGER_PLUGIN_TARGET} SHARED
    src/RmTrackerManager.cpp)
target_include_directories(${TRACKER_MANAGER_PLUGIN_TARGET} PUBLIC
    ${CMAKE_CURRENT_SOURCE_DIR}/include
    ${CMAKE_SOURCE_DIR}/src/app_plugin/include)
target_link_libraries(${TRACKER_MANAGER_PLUGIN_TARGET} PUBLIC
    app_interface_lib
    class_loader_lib
    google_logger_lib
    foxglove_viz
    tracker_core_lib
    # Vendored power_rune entry points (process_power_rune) for the rune_engine
    # switch; interface-only — transitively links power_rune_lib, plugins must
    # not include power_rune internal headers (T1).
    power_rune_interface_lib)

target_sources(${TRACKER_MANAGER_PLUGIN_TARGET} PRIVATE src/estimator_recorder.cpp)
target_link_libraries(${TRACKER_MANAGER_PLUGIN_TARGET} PUBLIC rosbag_io switch_config_lib shm_link_lib)
