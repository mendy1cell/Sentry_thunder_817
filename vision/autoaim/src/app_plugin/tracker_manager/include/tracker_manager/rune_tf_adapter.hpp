#pragma once
// ============================================================================
// rune_tf_adapter — car_frame TF tree for power_rune (plan integrate-power-rune T2).
//
// Upstream-verbatim replication of the 5-frame tree built by RP-26Rune's
// RuneTrackerManager:
//   /home/ben/VSG/reference/RP-26Rune/src/app_plugin/tracker_manager/src/RuneTrackerManager.cpp
//     initialize_tf_tree :43-63  (tree construction)
//     update_tf_tree     :70-98  (per-frame edge update)
//
// WHY this exists (do NOT substitute makeOdomToGimbal / makeGimbalToCamera):
//   power_rune calls calculate_relative_TF(car_frame, camera_frame)
//   (PowerRunePlane.cpp:180,1589) and runs gravity-aligned ballistics in that
//   "car frame". Our armor chain's makeTfTree (armor_solver.cpp:48-59) builds
//   only ecs_world/gimbal/camera and would throw "Error frame ID!"
//   (transform_tools.cpp:227-237) — and its axis semantics differ: the armor
//   chain treats ecs yaw/pitch/roll as RADIANS (Angle::from_rad), while the
//   rune chain treats them as DEGREES (Angle::from_degree). Replicate, do not
//   substitute.
//
// Topology (edge -> upstream lines):
//   car_frame ................... tree base (TFTree default base)
//   car -> ecs_world ............ :43 + :44-49 (fixed permutation vehicle_from_ecs)
//   ecs_world -> gimbal ......... :51 + :78-92 (per-frame ecs_from_gimbal * gimbal_bias)
//   gimbal -> camera ............ :52-62      (translation + fixed optical rotation)
//   car -> unbiased_camera ...... :63 + :94-97 (per-frame; retained for tree-shape
//                                               completeness only — power_rune never
//                                               references this frame)
//
// Config-sourced values (upstream track.json) become PARAMETERS with upstream
// defaults. Plan task T3 wires them from config/power_rune.json (G_R_G_true
// lives in its own section there, per plan T2):
//   gimbal_bias     <- G_R_G_true.Y_rotation_angle / X_rotation_angle
//                      (upstream :83-90; seed = identity)
//   camera_offset_m <- transform.x_offset / y_offset / z_offset, mm -> m
//                      (upstream :36-38, :52-55; default = upstream track.json)
//
// IMPORTANT (plan T7③, on-robot checklist — NOT proven by tests):
//   the PHYSICAL correctness of the car-frame axis order and gravity direction
//   (vehicle_from_ecs permutation, ecs_from_gimbal axis order, sign of the
//   gimbal_from_camera optical rotation) is an on-robot calibration item.
//   tests/rune_tf_test.cpp proves STRUCTURAL fidelity to upstream only,
//   not physical truth.
// ============================================================================

#include <Eigen/Dense>

#include "transform_tools/transform_tools.h"

#include "type/ECSData.hpp"

namespace tracker_manager
{

// Upstream RuneTrackerManager.cpp:83-90 — gimbal_bias = Ry(y_deg) * Rx(x_deg),
// angles in DEGREES (Angle::from_degree). Plan task T3 builds the bias matrix
// from config/power_rune.json's G_R_G_true section via this helper, preserving
// the upstream multiplication order.
[[nodiscard]] inline Eigen::Matrix3d makeGimbalBias(double gimbal_true_y_degree,
                                                    double gimbal_true_x_degree)
{
    using transform_tools::Angle;
    return (Eigen::AngleAxisd(Angle::from_degree(gimbal_true_y_degree).to_rad(),
                              Eigen::Vector3d::UnitY()) *
            Eigen::AngleAxisd(Angle::from_degree(gimbal_true_x_degree).to_rad(),
                              Eigen::Vector3d::UnitX()))
        .matrix();
}

// Per-frame (re)build of the upstream 5-frame car tree. Upstream mutates one
// long-lived tree in update_tf_tree (:70-98); our per-frame-rebuild caller gets
// the equivalent here — every edge is (re)constructed each call.
//
//   gimbal_bias     : calibration bias from G_R_G_true (default identity).
//   camera_offset_m : gimbal->camera translation in metres (default = upstream
//                     track.json: x=-128.5mm, y=0, z=44.1mm).
[[nodiscard]] transform_tools::TFTree buildRuneTfTree(
    const ECSData & ecs,
    const Eigen::Matrix3d & gimbal_bias = Eigen::Matrix3d::Identity(),
    const Eigen::Vector3d & camera_offset_m = Eigen::Vector3d(-0.1285, 0.0, 0.0441));

}  // namespace tracker_manager
