// T2 car_frame TF adapter tests (plan integrate-power-rune T2).
//
// Four cases:
//   (i)   tree contains all 5 frames and the base is car_frame
//   (ii)  car -> ecs_world edge rotation == the fixed permutation matrix
//         (element-wise, 1e-12) — guards against a silent sign flip
//   (iii) synthetic ECSData (roll=0.1, pitch=-0.05, yaw=1.2 deg) ->
//         calculate_relative_TF(car_frame, camera_frame) does not throw and
//         equals an INDEPENDENTLY recomputed car_T_camera (upstream formulas,
//         1e-9) — the recompute is written from the upstream source, not by
//         calling the adapter
//   (iv)  a 3-frame tree WITHOUT car_frame makes calculate_relative_TF(car_frame,
//         camera_frame) throw std::runtime_error (the exact failure this adapter
//         fixes: transform_tools.cpp:227-237 "Error frame ID!")
//
// STRUCTURAL fidelity to upstream only — physical axis/gravity correctness is an
// on-robot checklist item (plan T7③), NOT proven here.

#include <gtest/gtest.h>

#include <Eigen/Dense>

#include "tracker_manager/rune_tf_adapter.hpp"
#include "transform_tools/transform_tools.h"

#include "type/ECSData.hpp"

using namespace tracker_manager;
using namespace transform_tools;

namespace
{

// deg -> rad. Independent of transform_tools::Angle::from_degree (which is
// bit-identical for |deg| < 180 since no wrap occurs); the 1e-9 tolerance in
// test (iii) absorbs any 1-ULP pi-constant discrepancy.
constexpr double kDeg2Rad = 3.14159265358979323846 / 180.0;

ECSData makeEcs(double roll_deg, double pitch_deg, double yaw_deg)
{
    ECSData ecs{};
    ecs.enemy_color = MyColor::Blue;
    ecs.mode = AimMode::SmallRune;
    ecs.is_start = true;
    ecs.is_ready = true;
    ecs.roll = roll_deg;
    ecs.pitch = pitch_deg;
    ecs.yaw = yaw_deg;
    return ecs;
}

}  // namespace

// (i) ----------------------------------------------------------------------
TEST(RuneTfTree, ContainsAllFiveFramesWithCarBase)
{
    const TFTree tree = buildRuneTfTree(makeEcs(0.1, -0.05, 1.2));

    for (const FrameID id : {car_frame, ecs_world_frame, gimbal_frame,
                             unbiased_camera_frame, camera_frame})
        EXPECT_NE(tree.find(id), nullptr) << "missing frame id " << id;

    const TFNode * base = tree.find(car_frame);
    ASSERT_NE(base, nullptr);
    EXPECT_EQ(base->frame_id, car_frame);
    EXPECT_EQ(base->parent_node, nullptr);  // car_frame is the root
}

// (ii) ---------------------------------------------------------------------
TEST(RuneTfTree, CarToEcsWorldEdgeIsPermutationMatrix)
{
    const TFTree tree = buildRuneTfTree(makeEcs(0.1, -0.05, 1.2));

    // Upstream RuneTrackerManager.cpp:44-48 — vehicle_from_ecs.
    Eigen::Matrix3d expected;
    expected <<
        0.0, 1.0, 0.0,
        0.0, 0.0, -1.0,
        -1.0, 0.0, 0.0;

    // Direct edge rotation (the car -> ecs_world parent_T_this).
    const Eigen::Matrix3d edge = tree[ecs_world_frame].get_rotation();
    for (int r = 0; r < 3; ++r)
        for (int c = 0; c < 3; ++c)
            EXPECT_NEAR(edge(r, c), expected(r, c), 1e-12) << "edge(" << r << ',' << c << ')';

    // Also via the relative TF (guards the tree-composition path too).
    const TF rel = tree.calculate_relative_TF(car_frame, ecs_world_frame);
    const Eigen::Matrix3d rel_R = rel.get_rotation();
    for (int r = 0; r < 3; ++r)
        for (int c = 0; c < 3; ++c)
            EXPECT_NEAR(rel_R(r, c), expected(r, c), 1e-12) << "rel(" << r << ',' << c << ')';
}

// (iii) --------------------------------------------------------------------
TEST(RuneTfTree, RelativeCarToCameraMatchesIndependentRecompute)
{
    // Synthetic pose in DEGREES (upstream treats ecs yaw/pitch/roll as degrees).
    const double yaw = 1.2, pitch = -0.05, roll = 0.1;
    const ECSData ecs = makeEcs(roll, pitch, yaw);

    // Non-default params to exercise the parameter + multiplication-order path.
    // Upstream :83-90 — gimbal_bias = Ry(y_deg) * Rx(x_deg).
    const Eigen::Matrix3d bias =
        (Eigen::AngleAxisd(0.3 * kDeg2Rad, Eigen::Vector3d::UnitY()) *
         Eigen::AngleAxisd(-0.2 * kDeg2Rad, Eigen::Vector3d::UnitX())).matrix();
    // makeGimbalBias (adapter helper) must reproduce upstream :83-90.
    EXPECT_NEAR((makeGimbalBias(0.3, -0.2) - bias).norm(), 0.0, 1e-12);

    const Eigen::Vector3d camera_offset(0.12, -0.03, 0.05);

    const TFTree tree = buildRuneTfTree(ecs, bias, camera_offset);

    // --- Independent recompute from the upstream source (NOT via the adapter) ---
    // RuneTrackerManager.cpp:44-48 — vehicle_from_ecs.
    Eigen::Matrix3d vehicle_from_ecs;
    vehicle_from_ecs << 0, 1, 0, 0, 0, -1, -1, 0, 0;

    // :78-81 — ecs_from_gimbal = Rz(yaw)*Ry(pitch)*Rx(roll), degrees.
    const Eigen::Matrix3d ecs_from_gimbal =
        (Eigen::AngleAxisd(yaw * kDeg2Rad, Eigen::Vector3d::UnitZ()) *
         Eigen::AngleAxisd(pitch * kDeg2Rad, Eigen::Vector3d::UnitY()) *
         Eigen::AngleAxisd(roll * kDeg2Rad, Eigen::Vector3d::UnitX())).matrix();

    // :57-61 — gimbal_from_camera.
    Eigen::Matrix3d gimbal_from_camera;
    gimbal_from_camera << 0, 0, -1, 1, 0, 0, 0, -1, 0;

    // car_T_camera = car_T_ecs_world * ecs_world_T_gimbal * gimbal_T_camera
    //              = [vehicle_from_ecs|0] * [ecs_from_gimbal*bias|0] * [gimbal_from_camera|offset]
    // rotation    = vehicle_from_ecs * ecs_from_gimbal * bias * gimbal_from_camera
    // translation = vehicle_from_ecs * ecs_from_gimbal * bias * camera_offset
    const Eigen::Matrix3d exp_R = vehicle_from_ecs * ecs_from_gimbal * bias * gimbal_from_camera;
    const Eigen::Vector3d exp_t = vehicle_from_ecs * ecs_from_gimbal * bias * camera_offset;

    // --- Adapter result ---
    const TF car_T_camera = tree.calculate_relative_TF(car_frame, camera_frame);
    EXPECT_NEAR((car_T_camera.get_rotation() - exp_R).norm(), 0.0, 1e-9);
    EXPECT_NEAR((car_T_camera.get_offset() - exp_t).norm(), 0.0, 1e-9);
}

// (iv) ---------------------------------------------------------------------
TEST(RuneTfTree, MissingCarFrameThrows)
{
    // The armor-chain-shaped 3-frame tree (base ecs_world, no car_frame) — the
    // exact shape our makeTfTree builds. calculate_relative_TF(car_frame,
    // camera_frame) must throw "Error frame ID!" (transform_tools.cpp:227-237).
    TFTree tree(ecs_world_frame);
    tree.add_TF(TF(), ecs_world_frame, gimbal_frame);
    tree.add_TF(TF(), gimbal_frame, camera_frame);

    EXPECT_THROW(tree.calculate_relative_TF(car_frame, camera_frame), std::runtime_error);
}
