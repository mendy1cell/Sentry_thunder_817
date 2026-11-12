// rune_tf_adapter — see header for the full contract and upstream source map.
//
// This file is a verbatim replication of the tree built by RP-26Rune's
// RuneTrackerManager (initialize_tf_tree :43-63 + update_tf_tree :70-98).
// Every numeric constant is copied, not re-derived; every config-sourced value
// is a function parameter with the upstream default (see header).

#include "tracker_manager/rune_tf_adapter.hpp"

namespace tracker_manager
{

transform_tools::TFTree buildRuneTfTree(const ECSData & ecs,
                                        const Eigen::Matrix3d & gimbal_bias,
                                        const Eigen::Vector3d & camera_offset_m)
{
    using namespace transform_tools;

    // car_frame is the tree base (upstream TFTree defaults to car_frame).
    TFTree tree(car_frame);

    // car -> ecs_world : fixed permutation rotation.
    // RuneTrackerManager.cpp:43 (edge) + :44-49 (vehicle_from_ecs).
    tree.add_TF(TF(), car_frame, ecs_world_frame);
    Eigen::Matrix3d vehicle_from_ecs;
    vehicle_from_ecs <<
        0, 1, 0,
        0, 0, -1,
        -1, 0, 0;
    tree[ecs_world_frame].set_rotation(vehicle_from_ecs);

    // ecs_world -> gimbal : per-frame rotation.
    // RuneTrackerManager.cpp:51 (identity shell) + :78-81 (ecs_from_gimbal)
    // + :92 (set_rotation(ecs_from_gimbal * gimbal_bias)).
    tree.add_TF(TF(), ecs_world_frame, gimbal_frame);

    const Eigen::Matrix3d ecs_from_gimbal =
        Yaw(Angle::from_degree(ecs.yaw), RotationAxis::Z).to_rotation_mat() *
        Pitch(Angle::from_degree(ecs.pitch), RotationAxis::Y).to_rotation_mat() *
        Roll(Angle::from_degree(ecs.roll), RotationAxis::X).to_rotation_mat();

    tree[gimbal_frame].set_rotation(ecs_from_gimbal * gimbal_bias);

    // gimbal -> camera : translation + fixed optical rotation.
    // RuneTrackerManager.cpp:52-55 (edge + translation) + :57-62 (gimbal_from_camera).
    tree.add_TF(TF(camera_offset_m), gimbal_frame, camera_frame);

    Eigen::Matrix3d gimbal_from_camera;
    gimbal_from_camera <<
        0.0, 0.0, -1.0,
        1.0, 0.0, 0.0,
        0.0, -1.0, 0.0;
    tree[camera_frame].set_rotation(gimbal_from_camera);

    // car -> unbiased_camera : per-frame edge.
    // RuneTrackerManager.cpp:63 (edge) + :94-97 (offset + yaw update).
    // power_rune never references this frame — retained for upstream
    // tree-shape completeness only.
    tree.add_TF(TF(), car_frame, unbiased_camera_frame);

    const TF car_from_camera = tree.calculate_absolute_TF(camera_frame);
    tree[unbiased_camera_frame].setTF(car_from_camera.get_offset(),
                                      car_from_camera.calculate_yaw());

    // TFTree deletes its move constructor: a plain `return tree;` would
    // overload-resolve onto the deleted move. Return through an lvalue so the
    // copy constructor is selected (same pattern as armor_solver.cpp makeTfTree).
    const TFTree & out = tree;
    return out;
}

}  // namespace tracker_manager
