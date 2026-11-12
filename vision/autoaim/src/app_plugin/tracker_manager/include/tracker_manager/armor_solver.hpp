#pragma once
// ============================================================================
// armor_solver — PnP seam + camera->odom transform chain (T6b).
//
// 1) ArmorPnPSolver: ROS-free port of the PnP half of
//    rm_vision_ws/src/rm_auto_aim/armor_detector_openvino/src/mono_measure_tool.cpp
//    (small/large 3D points, SOLVEPNP_IPPE + refineYaw, distance-to-center).
//    The rm_vision detector node solved PnP before publishing armors; the
//    framework's nn_front buffer (NNArmorInfo) carries full-image keypoints
//    only, so the tracker plugin reconstructs the camera-frame pose here —
//    same math, moved across the plugin boundary (documented in
//    .omo/plans/rm-vision-to-autoaim-frame.md T6).
//
// 2) odom->gimbal->camera_optical transform chain replacing the rm_vision
//    tf2 stack (rm_gimbal_description/urdf/rm_gimbal.urdf.xacro):
//      odom -> gimbal_link       : rpy-only, from the InputFrame.ecs_data
//                                  snapshot (0x5A roll/pitch/yaw — parity with
//                                  rm_serial_driver.cpp:330-340 which broadcast
//                                  q.setRPY(packet.roll, packet.pitch, packet.yaw)).
//                                  G10 approved deviation: frame-time snapshot
//                                  instead of tf2 interpolation (residual sync
//                                  error <= ~1 serial period ~2.5 ms).
//      gimbal_link -> optical    : static extrinsics from config
//                                  (launch_params.yaml odom2camera xyz
//                                  "0.15 0.0 -0.01" + URDF camera_optical_joint
//                                  rpy "-pi/2 0 -pi/2").
//    Built with transform_tools::TF; the per-frame chain is also published in
//    TrackResult.tf_tree (base ecs_world_frame = odom).
//
// All ROS / tf2 headers are banned from this translation unit (plan T6
// MUST NOT) — Eigen + transform_tools only.
// ============================================================================

#include <cmath>
#include <filesystem>
#include <vector>

#include <opencv2/calib3d.hpp>
#include <opencv2/core.hpp>

#include <Eigen/Dense>

#include "transform_tools/transform_tools.h"

#include "type/ArmorClass.hpp"
#include "type/ECSData.hpp"

namespace tracker_manager
{

// Armor id-name table lives in type/ArmorClass.hpp (single source of truth).
// Aliases keep the historical tracker_manager:: names (NNArmorInfo::num is
// the index into the table) so existing call sites compile unchanged.
inline constexpr auto & kArmorNames = kArmorClassNames;
inline constexpr int kArmorNameCount = kArmorClassCount;

// ---------------------------------------------------------------------------
// Static extrinsics: gimbal_link -> camera_optical_frame (URDF semantics).
//   xyz : translation in gimbal frame (camera_joint origin)
//   rpy : URDF fixed-axis roll(x)/pitch(y)/yaw(z), R = Rz(yaw)*Ry(pitch)*Rx(roll)
//         (camera_joint rpy "0 0 0" composed with camera_optical_joint
//          rpy "-pi/2 0 -pi/2" -> the classic optical-frame rotation)
// Defaults reproduce launch_params.yaml odom2camera + rm_gimbal.urdf.xacro.
// ---------------------------------------------------------------------------
struct CameraExtrinsics
{
    Eigen::Vector3d xyz{0.15, 0.0, -0.01};
    Eigen::Vector3d rpy{-M_PI / 2, 0.0, -M_PI / 2};
};

// odom -> gimbal_link (rotation only; rpy from the ecs snapshot).
// Parity: tf2::Quaternion::setRPY(roll, pitch, yaw) = Rz(yaw)*Ry(pitch)*Rx(roll).
[[nodiscard]] transform_tools::TF makeOdomToGimbal(const ECSData & ecs);

// gimbal_link -> camera_optical_frame (static extrinsics).
[[nodiscard]] transform_tools::TF makeGimbalToCamera(const CameraExtrinsics & ext);

// Full per-frame chain odom -> camera_optical.
[[nodiscard]] transform_tools::TF makeOdomToCamera(const ECSData & ecs, const CameraExtrinsics & ext);

// Per-frame TF tree published in TrackResult.tf_tree:
//   ecs_world_frame(odom) --odom_T_gimbal--> gimbal_frame --extrinsics--> camera_frame
[[nodiscard]] transform_tools::TFTree makeTfTree(const ECSData & ecs, const CameraExtrinsics & ext);

// ---------------------------------------------------------------------------
// PnP seam (mono_measure_tool parity)
// ---------------------------------------------------------------------------

struct CameraPose
{
    Eigen::Vector3d position{Eigen::Vector3d::Zero()};      // in camera optical frame
    Eigen::Quaterniond orientation{Eigen::Quaterniond::Identity()};  // camera optical <- armor
};

class ArmorPnPSolver
{
public:
    ArmorPnPSolver(const cv::Mat & camera_matrix, const cv::Mat & dist_coeffs);

    // end_points: 4 keypoints in FULL-IMAGE pixel coordinates, model order
    // TL, BL, BR, TR (NNArmorInfo::end_points). large: use LARGE_ARMOR_3D_POINTS.
    // Returns false when solvePnP fails (caller skips the armor — parity with
    // "Calc target failed." in openvino_detector_node.cpp).
    // init_error_px/final_error_px: optional out params (default nullptr —
    // existing 3-arg call sites compile unchanged). When non-null they receive
    // the refineYaw reprojection error in pixels before/after the yaw search
    // (pure observability export, zero math change).
    [[nodiscard]] bool calcArmorPose(const std::vector<cv::Point2d> & end_points, bool large,
                                     CameraPose & pose, double * init_error_px = nullptr,
                                     double * final_error_px = nullptr) const;

    // Pixel distance of the armor keypoint centroid to the principal point
    // (mono_measure_tool calcDistanceToCenter parity; tracker init priority).
    [[nodiscard]] double distanceToImageCenter(const std::vector<cv::Point2d> & end_points) const;

    // mono_measure_tool 3D points: x=forward (armor normal), y=+left, z=+up.
    static const std::vector<cv::Point3f> SMALL_ARMOR_3D_POINTS;
    static const std::vector<cv::Point3f> LARGE_ARMOR_3D_POINTS;

private:
    [[nodiscard]] bool solvePnp(const std::vector<cv::Point2f> & points2d,
                                const std::vector<cv::Point3f> & points3d,
                                cv::Point3f & position, cv::Mat & rvec,
                                cv::SolvePnPMethod pnp_method) const;
    [[nodiscard]] bool refineYaw(const std::vector<cv::Point2f> & pts_2d,
                                 const std::vector<cv::Point3f> & pts_3d,
                                 const cv::Mat & tvec, cv::Mat & rvec,
                                 double * init_error_px = nullptr,
                                 double * final_error_px = nullptr) const;

    cv::Mat camera_intrinsic_;   // 3x3 CV_64F
    cv::Mat camera_distortion_;  // 1xN CV_64F
    cv::Point2d principal_point_;
};

// ---------------------------------------------------------------------------
// Camera intrinsics loader (camera_info.yaml, OpenCV FileStorage layout —
// same file the ThunderDetector config points at).
// ---------------------------------------------------------------------------
struct CameraInfo
{
    cv::Mat camera_matrix;  // 3x3 CV_64F
    cv::Mat dist_coeffs;    // 1x5 CV_64F
};

// Reads the camera-info YAML (camera_matrix.data 9 values +
// distortion_coefficients.data) via the shared header-patch parser
// (common/camera_info.hpp — reads both standard YAML and the OpenCV-dialect
// flavor directly, no fallback ladder). Throws std::runtime_error on any
// malformed input (declare()-time fail-fast).
[[nodiscard]] CameraInfo loadCameraInfoYaml(const std::filesystem::path & yaml_path);

}  // namespace tracker_manager
