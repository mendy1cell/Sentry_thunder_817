// armor_solver — see header for the full contract and source map.
//
// Behavior parity sources:
//   PnP seam      : rm_vision_ws/src/rm_auto_aim/armor_detector_openvino/src/mono_measure_tool.cpp
//   Intrinsics IO : common::loadCameraInfoYaml (same yaml file)
//   Transform chain: rm_gimbal.urdf.xacro + rm_serial_driver.cpp:330-340
//                    (q.setRPY(roll, pitch, yaw) == Rz(yaw)*Ry(pitch)*Rx(roll))

#include "tracker_manager/armor_solver.hpp"

#include <stdexcept>

#include "common/camera_info.hpp"

namespace tracker_manager
{

// ---------------------------------------------------------------------------
// Transform chain
// ---------------------------------------------------------------------------

transform_tools::TF makeOdomToGimbal(const ECSData & ecs)
{
    using namespace transform_tools;
    // Rz(yaw)*Ry(pitch)*Rx(roll) — set_rotation folds left-to-right, so the
    // Z-rotation (Roll class, axis Z) is leftmost, matching tf2 setRPY.
    return TF(Eigen::Vector3d::Zero(),
              Roll(Angle::from_rad(ecs.yaw)),
              Yaw(Angle::from_rad(ecs.pitch)),
              Pitch(Angle::from_rad(ecs.roll)));
}

transform_tools::TF makeGimbalToCamera(const CameraExtrinsics & ext)
{
    using namespace transform_tools;
    // URDF rpy semantics: R = Rz(yaw)*Ry(pitch)*Rx(roll), rpy = (roll, pitch, yaw).
    return TF(ext.xyz,
              Roll(Angle::from_rad(ext.rpy.z())),
              Yaw(Angle::from_rad(ext.rpy.y())),
              Pitch(Angle::from_rad(ext.rpy.x())));
}

transform_tools::TF makeOdomToCamera(const ECSData & ecs, const CameraExtrinsics & ext)
{
    return makeOdomToGimbal(ecs) * makeGimbalToCamera(ext);
}

transform_tools::TFTree makeTfTree(const ECSData & ecs, const CameraExtrinsics & ext)
{
    // odom(ecs_world_frame) -> gimbal(gimbal_frame) -> camera optical(camera_frame)
    transform_tools::TFTree tree(ecs_world_frame);
    tree.add_TF(makeOdomToGimbal(ecs), ecs_world_frame, gimbal_frame);
    tree.add_TF(makeGimbalToCamera(ext), gimbal_frame, camera_frame);
    // TFTree deletes its move constructor: a plain `return tree;` would
    // overload-resolve onto the deleted move. Return through an lvalue so the
    // copy constructor is selected (copy elision still applies where possible).
    const transform_tools::TFTree & out = tree;
    return out;
}

// ---------------------------------------------------------------------------
// PnP seam (mono_measure_tool.cpp parity — math untouched)
// ---------------------------------------------------------------------------

const std::vector<cv::Point3f> ArmorPnPSolver::SMALL_ARMOR_3D_POINTS = {
    {0,  0.066,  0.027},   // TL: y=+左, z=+上
    {0,  0.066, -0.027},   // BL: y=+左, z=-下
    {0, -0.066, -0.027},   // BR: y=-右, z=-下
    {0, -0.066,  0.027},   // TR: y=-右, z=+上
};
const std::vector<cv::Point3f> ArmorPnPSolver::LARGE_ARMOR_3D_POINTS = {
    {0,  0.1125,  0.027},
    {0,  0.1125, -0.027},
    {0, -0.1125, -0.027},
    {0, -0.1125,  0.027},
};

ArmorPnPSolver::ArmorPnPSolver(const cv::Mat & camera_matrix, const cv::Mat & dist_coeffs)
{
    cv::Mat k64;
    camera_matrix.convertTo(k64, CV_64F);
    camera_intrinsic_ = k64.reshape(0, 3).clone();

    cv::Mat d64;
    dist_coeffs.convertTo(d64, CV_64F);
    camera_distortion_ = d64.reshape(0, 1).clone();

    principal_point_ = cv::Point2d(camera_intrinsic_.at<double>(0, 2),
                                   camera_intrinsic_.at<double>(1, 2));
}

bool ArmorPnPSolver::solvePnp(const std::vector<cv::Point2f> & points2d,
                              const std::vector<cv::Point3f> & points3d,
                              cv::Point3f & position, cv::Mat & rvec,
                              cv::SolvePnPMethod pnp_method) const
{
    if (points2d.size() != points3d.size()) {
        return false;  // 投影点数量不匹配
    }
    cv::Mat trans = cv::Mat::zeros(3, 1, CV_64FC1);
    cv::Mat r;  // 旋转向量
    bool res = cv::solvePnP(
        points3d, points2d, camera_intrinsic_, camera_distortion_, r, trans, false, pnp_method);
    rvec = r.clone();
    position = cv::Point3f(trans);
    return res;
}

//通过判断大小装甲板去获取相应的识别距离 (calcArmorTarget parity)
bool ArmorPnPSolver::calcArmorPose(const std::vector<cv::Point2d> & end_points, bool large,
                                   CameraPose & pose, double * init_error_px,
                                   double * final_error_px) const
{
    if (end_points.size() != 4)
        return false;

    // NNArmorInfo stores Point2d; the detector fed Point2f into PnP — convert
    // back so the solver input matches the original data path bit-for-bit.
    std::vector<cv::Point2f> pts;
    pts.reserve(end_points.size());
    for (const auto & p : end_points)
        pts.emplace_back(static_cast<float>(p.x), static_cast<float>(p.y));

    const std::vector<cv::Point3f> & pts_3d =
        large ? LARGE_ARMOR_3D_POINTS : SMALL_ARMOR_3D_POINTS;

    cv::Point3f position;
    cv::Mat rvec;
    const bool result = solvePnp(pts, pts_3d, position, rvec, cv::SOLVEPNP_IPPE);
    if (result) {
        cv::Mat tvec_mat = (cv::Mat_<double>(3, 1) << position.x, position.y, position.z);
        refineYaw(pts, pts_3d, tvec_mat, rvec, init_error_px, final_error_px);

        cv::Mat rot_mat;
        cv::Rodrigues(rvec, rot_mat);
        Eigen::Matrix3d R;
        for (int r = 0; r < 3; ++r)
            for (int c = 0; c < 3; ++c)
                R(r, c) = rot_mat.at<double>(r, c);
        pose.position = Eigen::Vector3d(position.x, position.y, position.z);
        pose.orientation = Eigen::Quaterniond(R);
    }
    return result;
}

bool ArmorPnPSolver::refineYaw(const std::vector<cv::Point2f> & pts_2d,
                               const std::vector<cv::Point3f> & pts_3d,
                               const cv::Mat & tvec, cv::Mat & rvec, double * init_error_px,
                               double * final_error_px) const
{
    cv::Mat rot_mat;
    cv::Rodrigues(rvec, rot_mat);

    double init_yaw = std::atan2(rot_mat.at<double>(1, 0), rot_mat.at<double>(0, 0));
    double init_pitch = std::asin(-rot_mat.at<double>(2, 0));
    double init_roll = std::atan2(rot_mat.at<double>(2, 1), rot_mat.at<double>(2, 2));

    // Compute initial reprojection error with real tvec
    std::vector<cv::Point2f> proj_pts;
    cv::projectPoints(pts_3d, rvec, tvec, camera_intrinsic_, camera_distortion_, proj_pts);
    double init_error = 0.0;
    for (size_t i = 0; i < pts_2d.size(); i++) {
        double dx = proj_pts[i].x - pts_2d[i].x;
        double dy = proj_pts[i].y - pts_2d[i].y;
        init_error += std::sqrt(dx * dx + dy * dy);
    }
    double avg_init_error = init_error / static_cast<double>(pts_2d.size());

    if (avg_init_error < 2.0) {
        if (init_error_px)
            *init_error_px = avg_init_error;
        if (final_error_px)
            *final_error_px = avg_init_error;
        return true;
    }

    // ─── Helper lambda: reprojection error for a candidate yaw ───
    auto reprojError = [&](double yaw, double &best_err, cv::Mat &best_rvec) {
        double cr = std::cos(init_roll), sr = std::sin(init_roll);
        double cp = std::cos(init_pitch), sp = std::sin(init_pitch);
        double cy = std::cos(yaw), sy = std::sin(yaw);

        cv::Mat R = (cv::Mat_<double>(3, 3) <<
            cy * cp,                cy * sp * sr - sy * cr,  cy * sp * cr + sy * sr,
            sy * cp,                sy * sp * sr + cy * cr,  sy * sp * cr - cy * sr,
            -sp,                    cp * sr,                 cp * cr);

        cv::Mat candidate_rvec;
        cv::Rodrigues(R, candidate_rvec);

        std::vector<cv::Point2f> pts;
        cv::projectPoints(pts_3d, candidate_rvec, tvec, camera_intrinsic_, camera_distortion_, pts);

        double err = 0.0;
        for (size_t j = 0; j < pts_2d.size(); j++) {
            err += cv::norm(pts[j] - pts_2d[j]);
        }

        if (err < best_err) {
            best_err = err;
            best_rvec = candidate_rvec.clone();
        }
    };

    double best_error = avg_init_error;
    cv::Mat best_rvec = rvec.clone();

    // ─── Stage 1: Coarse search ±90°, step 3° ───
    constexpr double COARSE_STEP_RAD = 3.0 * CV_PI / 180.0;
    constexpr int COARSE_HALF = 30;  // ±90° at 3° step = 61 candidates
    for (int i = -COARSE_HALF; i <= COARSE_HALF; i++) {
        double yaw = init_yaw + i * COARSE_STEP_RAD;
        reprojError(yaw, best_error, best_rvec);
    }

    // ─── Stage 2: Fine search ±3° around best, step 0.5° ───
    cv::Mat coarse_rvec = best_rvec.clone();
    cv::Mat coarse_rot;
    cv::Rodrigues(coarse_rvec, coarse_rot);
    double best_yaw = std::atan2(coarse_rot.at<double>(1, 0), coarse_rot.at<double>(0, 0));

    constexpr double FINE_STEP_RAD = 0.5 * CV_PI / 180.0;
    constexpr int FINE_HALF = 6;  // ±3° at 0.5° step = 13 candidates
    for (int i = -FINE_HALF; i <= FINE_HALF; i++) {
        if (i == 0) continue;  // skip center (already evaluated in coarse)
        double yaw = best_yaw + i * FINE_STEP_RAD;
        reprojError(yaw, best_error, best_rvec);
    }

    rvec = best_rvec.clone();
    if (init_error_px)
        *init_error_px = avg_init_error;
    if (final_error_px)
        *final_error_px = best_error;
    return true;
}

double ArmorPnPSolver::distanceToImageCenter(const std::vector<cv::Point2d> & end_points) const
{
    // 像素空间下装甲板中心距离图像中心的像素距离（tracker init 优先级排序用）
    if (end_points.empty())
        return 0.0;
    cv::Point2d armor_center;
    for (const auto & p : end_points) {
        armor_center.x += p.x;
        armor_center.y += p.y;
    }
    armor_center.x /= static_cast<double>(end_points.size());
    armor_center.y /= static_cast<double>(end_points.size());
    const cv::Point2d dis_vec = principal_point_ - armor_center;
    return std::sqrt(dis_vec.dot(dis_vec));
}

// ---------------------------------------------------------------------------
// Intrinsics loader (camera_info.yaml, same file as the detector config)
// ---------------------------------------------------------------------------

CameraInfo loadCameraInfoYaml(const std::filesystem::path & yaml_path)
{
    // Thin wrapper over the shared header-patch parser (common/camera_info.hpp):
    // reads both standard YAML and OpenCV-dialect YAML directly — the former
    // FileStorage-then-hand-rolled-fallback ladder is obsolete (the header-patch
    // approach covers both dialects). The dist acceptance check lives here (the
    // shared parser reads it best-effort).
    const common::CameraInfoYaml parsed = common::loadCameraInfoYaml(yaml_path);
    if (parsed.dist_coeffs.empty())
        throw std::runtime_error("camera_info: distortion_coefficients.data missing");

    CameraInfo info;
    info.camera_matrix = parsed.camera_matrix;
    info.dist_coeffs = parsed.dist_coeffs;
    return info;
}

}  // namespace tracker_manager
