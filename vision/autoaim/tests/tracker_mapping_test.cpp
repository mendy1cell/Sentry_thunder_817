// T6 mapping/transform/reset golden tests (G21):
//   1) 12D state -> Aim/TrackResult golden mapping (Target.msg authority)
//   2) camera->odom transform chain: synthetic ecs rpy + static extrinsics ->
//      analytically verifiable odom points (incl. TFTree absolute TF)
//   3) PnP seam: synthetic pinhole projection of a tilted armor -> recovered
//      pose/normal parity
//   4) reset_tracker ControlSignal -> state machine back to LOST (and
//      re-DETECTING on the next frame); TEMP_LOST -> LOST timeout path
//   5) out-of-order / duplicate timestamps fuzz: no crash, finite outputs
#include <gtest/gtest.h>

#include <Eigen/Dense>
#include <cmath>
#include <filesystem>
#include <fstream>
#include <random>
#include <string>
#include <vector>

#include "armor_tracker/tracker.hpp"
#include "tracker_manager/armor_solver.hpp"
#include "type/ArmorClass.hpp"
#include "tracker_manager/tracker_mapping.hpp"
#include "tracker_manager/tracker_config.hpp"
#include "tracker_manager/tracker_node_core.hpp"

#include "time/time.hpp"
#include "type/ControlSignal.hpp"
#include "type/InputFrameWithNNResults.hpp"
#include "type/TrackResult.hpp"

using namespace tracker_manager;

namespace
{

// Production-ish node params (node_params.yaml /armor_tracker values).
TrackerNodeParams makeParams()
{
    TrackerNodeParams p;
    p.max_armor_distance = 10.0;
    p.max_armor_pitch = 0.6;
    p.filter_type = "ukf";
    p.ukf_alpha = 0.001;
    p.ukf_beta = 2.0;
    p.ukf_kappa = 0.0;
    p.s2qxyz = 0.12;
    p.s2qyaw = 4.0;
    p.s2qr = 0.9;
    p.r_xyz_factor = 0.002;
    p.r_yaw = 0.04;
    p.r_xy_delta_scale = 0.45;
    p.r_z_delta_scale = 0.8;
    p.r_yaw_delta_scale = 0.15;
    p.max_match_distance = 0.75;
    p.max_match_yaw_diff = 1.0;
    p.dz_lpf_alpha = 0.2;
    p.dz_max_step = 0.012;
    p.tracking_thres = 5;
    p.lost_time_thres = 0.05;  // shortened for the LOST-timeout test (5 misses @10ms)
    p.lost_time_thres_outpost = 0.5;
    p.lost_time_thres_balance = 0.4;
    p.max_prediction_duration = 0.3;
    p.max_dt = 1.0;
    p.nis_window_size = 50;
    p.nis_threshold = 9.49;
    p.nis_failure_rate_threshold = 0.4;
    p.nis_cooldown_after_jump = 5;
    return p;
}

ECSData makeEcs(double roll, double pitch, double yaw)
{
    ECSData ecs{};
    ecs.enemy_color = MyColor::Blue;
    ecs.mode = AimMode::AutoAim;
    ecs.is_start = true;
    ecs.is_ready = true;
    ecs.roll = roll;
    ecs.pitch = pitch;
    ecs.yaw = yaw;
    ecs.timestamp = timetool::now();
    return ecs;
}

// Static armor facing the origin (normal = +x in odom), rm_vision Armor POD.
rm_auto_aim::Armor makeArmor(const std::string & number = "2")
{
    rm_auto_aim::Armor armor;
    armor.number = number;
    armor.type = "small";
    armor.position = Eigen::Vector3d(1.0, 0.0, 0.3);
    armor.orientation = Eigen::Quaterniond::Identity();  // normal = (1,0,0) -> yaw 0
    armor.distance_to_image_center = 10.0;
    return armor;
}

rm_auto_aim::Armors makeArmors(timetool::Timestamp t, const std::vector<rm_auto_aim::Armor> & as)
{
    rm_auto_aim::Armors armors;
    armors.timestamp = t;
    armors.armors = as;
    return armors;
}

timetool::Timestamp atSeconds(double s)
{
    return timetool::Timestamp{} + std::chrono::duration_cast<
        std::chrono::nanoseconds>(std::chrono::duration<double, std::nano>(s * 1e9));
}

}  // namespace

// ---------------------------------------------------------------------------
// 1) Golden 12D mapping (Target.msg field order authority)
// ---------------------------------------------------------------------------
TEST(TrackerMapping, GoldenStateToAim)
{
    Eigen::VectorXd state(12);
    state << 1.5, -0.25, 2.5, 0.75, 0.35, -0.15, 0.7, 2.25, 0.26, 0.28, 0.05, -0.07;

    const Aim aim = mapToAim(state, /*armor_class=*/2);

    // (xc, vxc, yc, vyc, za, vza, yaw, v_yaw, r1) -> armor_state[0..8]
    const double expected[9] = {1.5, -0.25, 2.5, 0.75, 0.35, -0.15, 0.7, 2.25, 0.26};
    for (int i = 0; i < 9; ++i)
        EXPECT_DOUBLE_EQ(aim.armor_state[i], expected[i]) << "index " << i;
    // r2 -> another_R, dz -> delta_y, dz2 -> another_dz
    EXPECT_DOUBLE_EQ(aim.another_R, 0.28);
    EXPECT_DOUBLE_EQ(aim.delta_y, 0.05);
    EXPECT_DOUBLE_EQ(aim.another_dz, -0.07);
    EXPECT_EQ(aim.armor_class, 2);

    // Round trip back into the raw state layout.
    Eigen::VectorXd back(12);
    for (int i = 0; i < 9; ++i)
        back(i) = aim.armor_state[i];
    back(9) = aim.another_R;
    back(10) = aim.delta_y;
    back(11) = aim.another_dz;
    for (int i = 0; i < 12; ++i)
        EXPECT_DOUBLE_EQ(back(i), state(i)) << "round trip " << i;
}

TEST(TrackerMapping, ArmorClassTable)
{
    EXPECT_EQ(armorClassFromId("guard"), 0);
    EXPECT_EQ(armorClassFromId("1"), 1);
    EXPECT_EQ(armorClassFromId("2"), 2);
    EXPECT_EQ(armorClassFromId("3"), 3);
    EXPECT_EQ(armorClassFromId("4"), 4);
    EXPECT_EQ(armorClassFromId("5"), 5);
    EXPECT_EQ(armorClassFromId("outpost"), 6);
    EXPECT_EQ(armorClassFromId("base"), 7);
    EXPECT_EQ(armorClassFromId("base_big"), 8);
    EXPECT_EQ(armorClassFromId("nope"), -1);
}

TEST(TrackerMapping, MakeTrackResultTrackingAndIdle)
{
    const ECSData ecs = makeEcs(0.1, -0.2, 0.3);

    InputFrameWithNNResults frame;
    frame.input_frame.ecs_data = ecs;
    frame.input_frame.timestamp = atSeconds(12.5);

    // tracking snapshot with distinct state values
    TargetSnapshot snap;
    snap.tracking = true;
    snap.id = "3";
    snap.armors_num = 2;  // BALANCE_2
    snap.state << 1, 2, 3, 4, 5, 6, 7, 8, 9, 10, 11, 12;

    const CameraExtrinsics ext;  // defaults: xyz (0.15,0,-0.01), rpy (-pi/2,0,-pi/2)
    const TrackResult result = makeTrackResult(snap, frame, ext);

    EXPECT_EQ(result.timestamp, frame.input_frame.timestamp);
    EXPECT_EQ(result.mode, AimMode::AutoAim);
    EXPECT_TRUE(result.tracking);
    EXPECT_EQ(result.target_id, "3");
    EXPECT_EQ(result.armors_num, 2);
    ASSERT_EQ(result.aims.size(), 1u);
    EXPECT_EQ(result.aims[0].armor_class, 3);  // "3" -> table index
    EXPECT_DOUBLE_EQ(result.aims[0].armor_state[0], 1.0);
    EXPECT_DOUBLE_EQ(result.aims[0].armor_state[8], 9.0);
    EXPECT_DOUBLE_EQ(result.aims[0].another_R, 10.0);
    EXPECT_DOUBLE_EQ(result.aims[0].delta_y, 11.0);
    EXPECT_DOUBLE_EQ(result.aims[0].another_dz, 12.0);

    // TF tree carries the per-frame chain (checked further in TransformChain).
    EXPECT_NE(result.tf_tree.find(gimbal_frame), nullptr);
    EXPECT_NE(result.tf_tree.find(camera_frame), nullptr);

    // Idle snapshot: tracking=false -> aims empty, defaults preserved.
    TargetSnapshot idle;
    const TrackResult idle_result = makeTrackResult(idle, frame, ext);
    EXPECT_FALSE(idle_result.tracking);
    EXPECT_TRUE(idle_result.aims.empty());
    EXPECT_EQ(idle_result.armors_num, 0);
    EXPECT_TRUE(idle_result.target_id.empty());
}

// ---------------------------------------------------------------------------
// 2) Transform chain (G10 snapshot strategy)
// ---------------------------------------------------------------------------
TEST(TransformChain, IdentityEcsKnownPoint)
{
    // ecs rpy = 0: odom_T_camera = T(0.15,0,-0.01) * Rz(-pi/2)Rx(-pi/2).
    // A point 3 m ahead of the camera (optical +z) lands at odom (3.15, 0, -0.01).
    const ECSData ecs = makeEcs(0.0, 0.0, 0.0);
    const CameraExtrinsics ext;
    const transform_tools::TF odom_T_cam = makeOdomToCamera(ecs, ext);

    const Eigen::Vector3d p = odom_T_cam * Eigen::Vector3d(0.0, 0.0, 3.0);
    EXPECT_NEAR(p.x(), 3.15, 1e-12);
    EXPECT_NEAR(p.y(), 0.0, 1e-12);
    EXPECT_NEAR(p.z(), -0.01, 1e-12);

    // Optical axes map to the gimbal/odom convention: +z(forward)->+x,
    // +x(right)->-y, +y(down)->-z. (Directions: rotation only — TF::operator*
    // transforms points and would add the extrinsic translation.)
    const Eigen::Matrix3d R = odom_T_cam.get_rotation();
    const Eigen::Vector3d fwd = R * Eigen::Vector3d::UnitZ();
    const Eigen::Vector3d right = R * Eigen::Vector3d::UnitX();
    const Eigen::Vector3d down = R * Eigen::Vector3d::UnitY();
    EXPECT_NEAR((fwd - Eigen::Vector3d::UnitX()).norm(), 0.0, 1e-12);
    EXPECT_NEAR((right + Eigen::Vector3d::UnitY()).norm(), 0.0, 1e-12);
    EXPECT_NEAR((down + Eigen::Vector3d::UnitZ()).norm(), 0.0, 1e-12);
}

TEST(TransformChain, GimbalYawQuarterTurn)
{
    // ecs yaw = pi/2 (tf2 setRPY(0,0,pi/2) parity: R = Rz(pi/2)):
    // the identity-chain odom point (3.15, 0, -0.01) rotates to (0, 3.15, -0.01).
    const ECSData ecs = makeEcs(0.0, 0.0, M_PI / 2);
    const CameraExtrinsics ext;
    const Eigen::Vector3d p = makeOdomToCamera(ecs, ext) * Eigen::Vector3d(0.0, 0.0, 3.0);
    EXPECT_NEAR(p.x(), 0.0, 1e-12);
    EXPECT_NEAR(p.y(), 3.15, 1e-12);
    EXPECT_NEAR(p.z(), -0.01, 1e-12);
}

TEST(TransformChain, RotationIsometryAndTree)
{
    const ECSData ecs = makeEcs(0.35, -0.22, 1.1);  // arbitrary gimbal pose
    const CameraExtrinsics ext;

    const transform_tools::TF odom_T_cam = makeOdomToCamera(ecs, ext);
    const Eigen::Matrix3d R = odom_T_cam.get_rotation();
    EXPECT_NEAR((R.transpose() * R - Eigen::Matrix3d::Identity()).norm(), 0.0, 1e-12);

    // TFTree absolute TF of the camera frame must equal the direct product.
    const transform_tools::TFTree tree = makeTfTree(ecs, ext);
    const transform_tools::TF abs_cam = tree.calculate_absolute_TF(camera_frame);
    const Eigen::Vector3d probe(0.3, -0.7, 2.2);
    const Eigen::Vector3d direct = odom_T_cam * probe;
    const Eigen::Vector3d via_tree = abs_cam * probe;
    EXPECT_NEAR((direct - via_tree).norm(), 0.0, 1e-12);

    // Relative TF gimbal->camera: rotation-only check (calculate_relative_TF
    // returns a full SE3 — TF::operator* on a direction would add the
    // extrinsic translation).
    const transform_tools::TF gimbal_T_cam = tree.calculate_relative_TF(gimbal_frame, camera_frame);
    const Eigen::Vector3d rel = gimbal_T_cam.get_rotation() * Eigen::Vector3d(0.0, 0.0, 1.0);
    EXPECT_NEAR(rel.x(), 1.0, 1e-12);  // optical forward -> gimbal +x
    EXPECT_NEAR(rel.y(), 0.0, 1e-12);
    EXPECT_NEAR(rel.z(), 0.0, 1e-12);
}

// ---------------------------------------------------------------------------
// 3) PnP seam (mono_measure_tool parity, synthetic pinhole camera)
// ---------------------------------------------------------------------------
TEST(PnpSeam, RecoversTiltedArmorPose)
{
    // Zero-distortion pinhole: fx = fy = 1000, cx = 640, cy = 512.
    const cv::Mat K = (cv::Mat_<double>(3, 3) << 1000, 0, 640, 0, 1000, 512, 0, 0, 1);
    const cv::Mat D = (cv::Mat_<double>(1, 5) << 0, 0, 0, 0, 0);
    const ArmorPnPSolver solver(K, D);

    // Armor tilted by theta about the vertical, 3 m ahead of the camera.
    // Armor frame: x = normal, y = +left, z = +up. Optical: x right, y down, z fwd.
    const double theta = 0.3;
    Eigen::Matrix3d R;
    R.col(0) = Eigen::Vector3d(std::sin(theta), 0.0, -std::cos(theta));  // normal
    R.col(1) = Eigen::Vector3d(std::cos(theta), 0.0, std::sin(theta));   // +left
    R.col(2) = Eigen::Vector3d(0.0, -1.0, 0.0);                          // +up
    const Eigen::Vector3d t(0.02, -0.03, 3.0);

    std::vector<cv::Point2d> end_points;
    for (const auto & p3 : ArmorPnPSolver::SMALL_ARMOR_3D_POINTS) {
        const Eigen::Vector3d pc = R * Eigen::Vector3d(p3.x, p3.y, p3.z) + t;
        end_points.emplace_back(1000.0 * pc.x() / pc.z() + 640.0,
                                1000.0 * pc.y() / pc.z() + 512.0);
    }

    CameraPose pose;
    ASSERT_TRUE(solver.calcArmorPose(end_points, /*large=*/false, pose));

    EXPECT_NEAR((pose.position - t).norm(), 0.0, 2e-3);
    const Eigen::Vector3d normal = pose.orientation * Eigen::Vector3d(1, 0, 0);
    const Eigen::Vector3d normal_gt = R.col(0);
    // refineYaw quantizes the yaw search at 0.5 deg — allow ~1 deg total.
    EXPECT_NEAR(std::acos(std::min(1.0, std::abs(normal.dot(normal_gt)))), 0.0, 1.0 * M_PI / 180.0);
}

TEST(PnpSeam, DistanceToImageCenter)
{
    const cv::Mat K = (cv::Mat_<double>(3, 3) << 1000, 0, 640, 0, 1000, 512, 0, 0, 1);
    const cv::Mat D = (cv::Mat_<double>(1, 5) << 0, 0, 0, 0, 0);
    const ArmorPnPSolver solver(K, D);

    const std::vector<cv::Point2d> pts = {{650, 500}, {650, 504}, {658, 504}, {658, 500}};
    // centroid (654, 502) vs principal point (640, 512) -> sqrt(14^2 + 10^2)
    EXPECT_NEAR(solver.distanceToImageCenter(pts), std::sqrt(14.0 * 14.0 + 10.0 * 10.0), 1e-9);
}

TEST(IntrinsicsLoader, LoadsProductionCameraInfoYaml)
{
    // Exercises the exact production path (plain ROS-style YAML that
    // cv::FileStorage cannot parse -> fallback subset parser).
    const std::filesystem::path root =
        std::filesystem::canonical("/proc/self/exe").parent_path().parent_path();
    const CameraInfo info = loadCameraInfoYaml(root / "config" / "plugins" / "camera_info.yaml");

    ASSERT_EQ(info.camera_matrix.rows, 3);
    ASSERT_EQ(info.camera_matrix.cols, 3);
    // Front camera (config/plugins/camera_info.yaml, rm_vision 8mm block).
    EXPECT_NEAR(info.camera_matrix.at<double>(0, 0), 2430.28575, 1e-9);  // fx
    EXPECT_NEAR(info.camera_matrix.at<double>(1, 1), 2431.0286, 1e-9);   // fy
    EXPECT_NEAR(info.camera_matrix.at<double>(0, 2), 749.5614, 1e-9);    // cx
    EXPECT_NEAR(info.camera_matrix.at<double>(1, 2), 554.57439, 1e-9);   // cy
    ASSERT_EQ(info.dist_coeffs.cols, 5);
    EXPECT_NEAR(info.dist_coeffs.at<double>(0, 0), -0.071367, 1e-9);
}

TEST(TrackerConfig, LoadsProductionJsonWithNodeParamsValues)
{
    // declare()-time production path: item-by-item node_params.yaml values.
    const std::filesystem::path root =
        std::filesystem::canonical("/proc/self/exe").parent_path().parent_path();
    const TrackerConfig config =
        loadTrackerConfig(root / "config" / "plugins" / "TrackerManager.json", root);

    EXPECT_EQ(config.target_frame, "odom");
    EXPECT_EQ(config.camera_info_path, root / "config" / "plugins" / "camera_info.yaml");
    // Extrinsics: launch_params.yaml odom2camera xyz + URDB optical rpy.
    EXPECT_NEAR(config.extrinsics.xyz.x(), 0.15, 1e-12);
    EXPECT_NEAR(config.extrinsics.xyz.y(), 0.0, 1e-12);
    EXPECT_NEAR(config.extrinsics.xyz.z(), -0.01, 1e-12);
    EXPECT_NEAR(config.extrinsics.rpy.x(), -M_PI / 2, 1e-12);
    EXPECT_NEAR(config.extrinsics.rpy.y(), 0.0, 1e-12);
    EXPECT_NEAR(config.extrinsics.rpy.z(), -M_PI / 2, 1e-12);
    // node_params.yaml /armor_tracker production values.
    EXPECT_EQ(config.node.filter_type, "ukf");
    EXPECT_NEAR(config.node.ukf_alpha, 0.001, 1e-12);
    EXPECT_NEAR(config.node.s2qxyz, 0.25, 1e-12);
    EXPECT_NEAR(config.node.s2qyaw, 4.0, 1e-12);
    EXPECT_NEAR(config.node.s2qr, 0.9, 1e-12);
    EXPECT_NEAR(config.node.r_xyz_factor, 0.002, 1e-12);
    EXPECT_NEAR(config.node.r_yaw, 0.04, 1e-12);
    EXPECT_NEAR(config.node.max_match_distance, 0.75, 1e-12);
    EXPECT_NEAR(config.node.dz_lpf_alpha, 0.2, 1e-12);
    EXPECT_NEAR(config.node.dz_max_step, 0.012, 1e-12);
    EXPECT_EQ(config.node.tracking_thres, 5);
    EXPECT_NEAR(config.node.lost_time_thres, 1.0, 1e-12);
    EXPECT_NEAR(config.node.max_prediction_duration, 0.3, 1e-12);
    EXPECT_NEAR(config.node.max_dt, 1.0, 1e-12);
    EXPECT_EQ(config.node.nis_window_size, 50);
    EXPECT_NEAR(config.node.nis_threshold, 9.49, 1e-12);
    EXPECT_NEAR(config.node.nis_failure_rate_threshold, 0.4, 1e-12);
    EXPECT_EQ(config.node.nis_cooldown_after_jump, 5);

    // Fail-fast: a config with a non-odom target_frame must throw.
    std::filesystem::path bad = std::filesystem::temp_directory_path() / "t6_bad_cfg.json";
    {
        std::ifstream src(root / "config" / "plugins" / "TrackerManager.json");
        std::string content((std::istreambuf_iterator<char>(src)),
                            std::istreambuf_iterator<char>());
        const auto pos = content.find("\"odom\"");
        ASSERT_NE(pos, std::string::npos);
        content.replace(pos, 6, "\"foo\"");
        std::ofstream(bad) << content;
    }
    EXPECT_THROW(loadTrackerConfig(bad, root), std::runtime_error);
}

// ---------------------------------------------------------------------------
// 4) Node core: state machine + reset_tracker ControlSignal -> LOST
// ---------------------------------------------------------------------------
TEST(TrackerNodeCore, ResetControlSignalReturnsToLost)
{
    TrackerNodeCore core(makeParams());

    // Drive LOST -> DETECTING -> TRACKING with a static armor (10 ms frames).
    TargetSnapshot snap;
    for (int i = 0; i <= 6; ++i) {
        snap = core.process(makeArmors(atSeconds(i * 0.01), {makeArmor()}));
        ASSERT_TRUE(core.tracker().target_state.array().allFinite()) << "frame " << i;
    }
    // 1 init + 6 matched updates (> tracking_thres = 5) -> TRACKING.
    ASSERT_EQ(core.tracker().tracker_state, rm_auto_aim::Tracker::TRACKING);
    EXPECT_TRUE(snap.tracking);
    EXPECT_EQ(snap.id, "2");
    EXPECT_EQ(snap.armors_num, 4);  // "2" small -> NORMAL_4

    // Negative control first: reset_tracker = false must NOT reset.
    ControlSignal no_reset{};
    no_reset.reset_tracker = false;
    core.apply_control(no_reset);
    EXPECT_EQ(core.tracker().tracker_state, rm_auto_aim::Tracker::TRACKING);

    // reset_tracker = true -> LOST (reset service parity: state only).
    ControlSignal reset{};
    reset.reset_tracker = true;
    core.apply_control(reset);
    EXPECT_EQ(core.tracker().tracker_state, rm_auto_aim::Tracker::LOST);

    // Snapshot after reset is idle, and the next frame re-inits to DETECTING.
    const TargetSnapshot after_reset =
        core.process(makeArmors(atSeconds(10.0), {makeArmor()}));
    EXPECT_FALSE(after_reset.tracking);
    EXPECT_EQ(core.tracker().tracker_state, rm_auto_aim::Tracker::DETECTING);
}

TEST(TrackerNodeCore, TempLostTimesOutToLostAndPredicts)
{
    TrackerNodeCore core(makeParams());

    for (int i = 0; i <= 6; ++i)
        (void)core.process(makeArmors(atSeconds(i * 0.01), {makeArmor()}));
    ASSERT_EQ(core.tracker().tracker_state, rm_auto_aim::Tracker::TRACKING);

    // Missing detections: TRACKING -> TEMP_LOST (adaptive prediction keeps
    // tracking=true while prediction_duration <= max), then LOST after the
    // lost_time_thres window (0.05 s / 0.01 s = 5 misses).
    double t = 0.07;
    for (int miss = 1; miss <= 5; ++miss, t += 0.01) {
        const TargetSnapshot snap = core.process(makeArmors(atSeconds(t), {}));
        ASSERT_EQ(core.tracker().tracker_state, rm_auto_aim::Tracker::TEMP_LOST) << miss;
        EXPECT_TRUE(snap.tracking) << miss;  // still predicting
        EXPECT_TRUE(snap.state.array().allFinite()) << miss;
    }
    const TargetSnapshot lost = core.process(makeArmors(atSeconds(t), {}));
    EXPECT_EQ(core.tracker().tracker_state, rm_auto_aim::Tracker::LOST);
    EXPECT_FALSE(lost.tracking);
}

// ---------------------------------------------------------------------------
// 5) Fuzz: out-of-order / duplicate / huge-gap timestamps never crash
// ---------------------------------------------------------------------------
TEST(TrackerNodeCore, OutOfOrderTimestampsDoNotCrash)
{
    TrackerNodeCore core(makeParams());
    std::mt19937 rng(20260824);
    std::uniform_real_distribution<double> stamp_dist(0.0, 10.0);

    for (int i = 0; i < 100; ++i) {
        const bool detect = (rng() % 4) != 0;
        const rm_auto_aim::Armors armors =
            makeArmors(atSeconds(stamp_dist(rng)),
                       detect ? std::vector<rm_auto_aim::Armor>{makeArmor()} : std::vector<rm_auto_aim::Armor>{});
        const TargetSnapshot snap = core.process(armors);
        EXPECT_TRUE(snap.state.array().allFinite()) << i;
    }
    // dt_ is only computed on update frames (LOST->init frames keep the
    // previous value, rm_vision parity); on update frames the guard clamps
    // it strictly positive, which the ResetControlSignal/TempLost sequences
    // above already exercised.
}

// ---------------------------------------------------------------------------
// 6) Current-armor basis: r1/z always describe the tracked armor
// ---------------------------------------------------------------------------
namespace
{
Eigen::VectorXd sampleState()
{
    Eigen::VectorXd s(12);
    // xc vxc yc vyc za vza yaw vyaw r1 r2 dz dz2
    s << 3.0, 0.1, 1.0, -0.2, 0.30, 0.0, 0.4, 6.0, 0.20, 0.25, 0.05, -0.03;
    return s;
}
}  // namespace

TEST(CurrentArmorBasis, FourPlatesPair0Unchanged)
{
    const Eigen::VectorXd s = sampleState();
    const Eigen::VectorXd out = toCurrentArmorBasis(s, rm_auto_aim::ArmorsNum::NORMAL_4, 0);
    EXPECT_TRUE(out.isApprox(s));
}

TEST(CurrentArmorBasis, FourPlatesPair1SwapsRadiusAndHeight)
{
    const Eigen::VectorXd s = sampleState();
    const Eigen::VectorXd out = toCurrentArmorBasis(s, rm_auto_aim::ArmorsNum::NORMAL_4, 1);
    EXPECT_DOUBLE_EQ(out(8), 0.25);         // tracked armor radius = old r2
    EXPECT_DOUBLE_EQ(out(9), 0.20);         // adjacent pair radius = old r1
    EXPECT_DOUBLE_EQ(out(4), 0.30 + 0.05);  // tracked armor height za+dz
    EXPECT_DOUBLE_EQ(out(10), -0.05);       // adjacent pair = za = z - dz
    // Physical heights preserved: tracked z and adjacent z+dz' map back.
    EXPECT_DOUBLE_EQ(out(4) + out(10), s(4));
    for (int i : {0, 1, 2, 3, 5, 6, 7, 11})
        EXPECT_DOUBLE_EQ(out(i), s(i)) << i;
}

TEST(CurrentArmorBasis, OutpostRotatesOffsets)
{
    const Eigen::VectorXd s = sampleState();  // off = {0, 0.05, -0.03}
    for (int k = 0; k < 3; ++k)
    {
        const Eigen::VectorXd out =
            toCurrentArmorBasis(s, rm_auto_aim::ArmorsNum::OUTPOST_3, k);
        const double off[3] = {0.0, 0.05, -0.03};
        // plate i (yaw + i*120deg) is pair (k+i)%3: absolute heights preserved
        EXPECT_NEAR(out(4), s(4) + off[k], 1e-12) << k;
        EXPECT_NEAR(out(4) + out(10), s(4) + off[(k + 1) % 3], 1e-12) << k;
        EXPECT_NEAR(out(4) + out(11), s(4) + off[(k + 2) % 3], 1e-12) << k;
        EXPECT_DOUBLE_EQ(out(8), s(8)) << k;
    }
}

TEST(CurrentArmorBasis, BalanceUnchanged)
{
    const Eigen::VectorXd s = sampleState();
    EXPECT_TRUE(toCurrentArmorBasis(s, rm_auto_aim::ArmorsNum::BALANCE_2, 1).isApprox(s));
}

// ---------------------------------------------------------------------------
// 7) Manual target select (0x5A bit3-5)
// ---------------------------------------------------------------------------
namespace
{
// Armor at azimuth `az` (odom, CCW positive), 3 m away, facing the origin.
rm_auto_aim::Armor armorAt(const std::string & number, double az, double center_px)
{
    rm_auto_aim::Armor a;
    a.number = number;
    a.type = "small";
    a.position = Eigen::Vector3d(3.0 * std::cos(az), 3.0 * std::sin(az), 0.3);
    a.orientation = Eigen::Quaterniond(Eigen::AngleAxisd(az, Eigen::Vector3d::UnitZ()));
    a.distance_to_image_center = center_px;
    return a;
}

TrackerNodeParams selectParams()
{
    TrackerNodeParams p = makeParams();
    p.target_select_enable = true;
    p.target_select_lock_timeout = 0.5;
    p.target_select_pending_timeout = 0.05;
    return p;
}

ControlSignal bits(bool relock, bool left, bool right)
{
    ControlSignal c{};
    c.select_relock = relock;
    c.select_left = left;
    c.select_right = right;
    return c;
}

// Three vehicles: "3" left (+0.2 rad), "2" middle (0), "4" right (-0.2 rad).
std::vector<rm_auto_aim::Armor> threeCars()
{
    return {armorAt("3", 0.2, 200.0), armorAt("2", 0.0, 5.0), armorAt("4", -0.2, 220.0)};
}

void trackUntilTracking(TrackerNodeCore & core, double & t)
{
    for (int i = 0; i <= 6; ++i, t += 0.01)
        (void)core.process(makeArmors(atSeconds(t), threeCars()), 0.0);
    ASSERT_EQ(core.tracker().tracker_state, rm_auto_aim::Tracker::TRACKING);
}
}  // namespace

TEST(TargetSelect, PickSideArmor)
{
    const auto armors = makeArmors(atSeconds(0.0), threeCars());
    EXPECT_EQ(pickSideArmor(armors, 0.0, /*left=*/true, "2"), 0);    // "3"
    EXPECT_EQ(pickSideArmor(armors, 0.0, /*left=*/false, "2"), 2);   // "4"
    EXPECT_EQ(pickSideArmor(armors, 0.2, /*left=*/true, "3"), -1);   // nothing left of "3"
    EXPECT_EQ(pickSideArmor(armors, 0.1, /*left=*/false, ""), 1);    // nearest right = "2"
}

TEST(TargetSelect, LeftRightSwitchesVehicleAndLocks)
{
    TrackerNodeCore core(selectParams());
    double t = 0.0;
    trackUntilTracking(core, t);
    EXPECT_EQ(core.tracker().tracked_id, "2");  // nearest image center

    core.apply_control(bits(false, true, false));  // rising edge: left
    (void)core.process(makeArmors(atSeconds(t), threeCars()), 0.0);
    t += 0.01;
    EXPECT_EQ(core.tracker().tracked_id, "3");
    EXPECT_EQ(core.tracker().tracker_state, rm_auto_aim::Tracker::DETECTING);
    EXPECT_EQ(core.locked_id(), "3");

    // Held bit (no new edge) does not re-trigger.
    core.apply_control(bits(false, true, false));
    EXPECT_EQ(core.pending_select(), SelectCommand::None);

    // Release then right: from "3" the nearest vehicle on the right is "2".
    core.apply_control(bits(false, false, false));
    core.apply_control(bits(false, false, true));
    (void)core.process(makeArmors(atSeconds(t), threeCars()), 0.0);
    EXPECT_EQ(core.tracker().tracked_id, "2");
    EXPECT_EQ(core.locked_id(), "2");
}

TEST(TargetSelect, RelockPicksImageCenterAndLockReacquiresSameId)
{
    TrackerNodeCore core(selectParams());
    double t = 0.0;
    // Only "3" and "4" visible first; auto init picks "3" (closer to center).
    std::vector<rm_auto_aim::Armor> two = {armorAt("3", 0.2, 50.0), armorAt("4", -0.2, 60.0)};
    for (int i = 0; i <= 6; ++i, t += 0.01)
        (void)core.process(makeArmors(atSeconds(t), two), 0.0);
    ASSERT_EQ(core.tracker().tracked_id, "3");

    // Operator moves crosshair onto "4" and presses relock.
    two[1].distance_to_image_center = 1.0;
    core.apply_control(bits(true, false, false));
    (void)core.process(makeArmors(atSeconds(t), two), 0.0);
    t += 0.01;
    EXPECT_EQ(core.tracker().tracked_id, "4");
    EXPECT_EQ(core.locked_id(), "4");

    // reset_tracker (session change) drops the manual lock as well.
    ControlSignal reset{};
    reset.reset_tracker = true;
    core.apply_control(reset);
    EXPECT_TRUE(core.locked_id().empty());
    EXPECT_EQ(core.tracker().tracker_state, rm_auto_aim::Tracker::LOST);
}

TEST(TargetSelect, LockBlocksOtherIdsUntilTimeout)
{
    TrackerNodeCore core(selectParams());
    double t = 0.0;
    trackUntilTracking(core, t);
    core.apply_control(bits(false, false, true));  // right -> "4"
    (void)core.process(makeArmors(atSeconds(t), threeCars()), 0.0);
    t += 0.01;
    ASSERT_EQ(core.locked_id(), "4");

    // "4" disappears; tracker goes TEMP_LOST -> LOST (lost_time_thres 0.05 s).
    const std::vector<rm_auto_aim::Armor> others = {armorAt("3", 0.2, 200.0),
                                                    armorAt("2", 0.0, 5.0)};
    for (int i = 0; i < 20 && core.tracker().tracker_state != rm_auto_aim::Tracker::LOST;
         ++i, t += 0.01)
        (void)core.process(makeArmors(atSeconds(t), others), 0.0);
    ASSERT_EQ(core.tracker().tracker_state, rm_auto_aim::Tracker::LOST);

    // Within lock_timeout (0.5 s): other ids are ignored, stays LOST.
    for (int i = 0; i < 10; ++i, t += 0.01)
        (void)core.process(makeArmors(atSeconds(t), others), 0.0);
    EXPECT_EQ(core.tracker().tracker_state, rm_auto_aim::Tracker::LOST);
    EXPECT_EQ(core.locked_id(), "4");

    // After the timeout the lock releases and auto init resumes ("2").
    for (int i = 0; i < 60 && core.tracker().tracker_state == rm_auto_aim::Tracker::LOST;
         ++i, t += 0.01)
        (void)core.process(makeArmors(atSeconds(t), others), 0.0);
    EXPECT_TRUE(core.locked_id().empty());
    EXPECT_EQ(core.tracker().tracked_id, "2");
}

TEST(TargetSelect, PendingCommandTimesOutWithoutCandidate)
{
    TrackerNodeCore core(selectParams());
    double t = 0.0;
    trackUntilTracking(core, t);
    // Only "2" visible: nothing to the left -> command waits, then drops.
    const std::vector<rm_auto_aim::Armor> only = {armorAt("2", 0.0, 5.0)};
    core.apply_control(bits(false, true, false));
    for (int i = 0; i < 10; ++i, t += 0.01)
        (void)core.process(makeArmors(atSeconds(t), only), 0.0);
    EXPECT_EQ(core.pending_select(), SelectCommand::None);
    EXPECT_EQ(core.tracker().tracked_id, "2");
    EXPECT_EQ(core.tracker().tracker_state, rm_auto_aim::Tracker::TRACKING);
}

TEST(TrackerNodeCore, TempLostTrackingDoesNotFlickerOnJitteryDt)
{
    TrackerNodeParams p = makeParams();
    p.lost_time_thres = 1.0;
    p.max_prediction_duration = 0.3;
    TrackerNodeCore core(p);

    double t = 0.0;
    for (int i = 0; i < 8; ++i) {
        t += 0.007;
        (void)core.process(makeArmors(atSeconds(t), {makeArmor()}));
    }
    ASSERT_EQ(core.tracker().tracker_state, rm_auto_aim::Tracker::TRACKING);

    // Feed alternating 4 ms / 12 ms empty frames across the 0.3 s prediction
    // cutoff and the 1.0 s lost cutoff: tracking must transition true -> false
    // once and never flicker back to true, and TEMP_LOST must not drop early.
    bool saw_false = false;
    double elapsed = 0.0;
    for (int i = 0; i < 140; ++i) {
        const double step = (i % 2 == 0) ? 0.004 : 0.012;
        t += step;
        elapsed += step;
        const TargetSnapshot snap = core.process(makeArmors(atSeconds(t), {}));
        if (elapsed <= p.max_prediction_duration - 1e-6) {
            EXPECT_TRUE(snap.tracking) << "elapsed=" << elapsed;
            EXPECT_EQ(core.tracker().tracker_state, rm_auto_aim::Tracker::TEMP_LOST);
        } else if (elapsed <= p.lost_time_thres - 1e-6) {
            EXPECT_FALSE(snap.tracking) << "elapsed=" << elapsed;
            EXPECT_EQ(core.tracker().tracker_state, rm_auto_aim::Tracker::TEMP_LOST);
            saw_false = true;
        }
        if (saw_false)
            EXPECT_FALSE(snap.tracking) << "flicker at elapsed=" << elapsed;
    }
    EXPECT_TRUE(saw_false);
    EXPECT_EQ(core.tracker().tracker_state, rm_auto_aim::Tracker::LOST);
}


TEST(TargetSelect, DisabledSwitchIgnoresBits)
{
    TrackerNodeCore core(makeParams());  // target_select_enable = false
    double t = 0.0;
    trackUntilTracking(core, t);
    core.apply_control(bits(true, true, true));
    (void)core.process(makeArmors(atSeconds(t), threeCars()), 0.0);
    EXPECT_EQ(core.pending_select(), SelectCommand::None);
    EXPECT_EQ(core.tracker().tracked_id, "2");
    EXPECT_TRUE(core.locked_id().empty());
}
