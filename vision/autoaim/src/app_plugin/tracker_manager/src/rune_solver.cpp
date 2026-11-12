// rune_solver — see header for the contract and source map.
//
// Source (behavior parity, ZERO math change):
//   /home/ben/VSG/reference/rm_vision_ws/src/rm_auto_aim/rune_solver/src/rune_solver.cpp

#include "tracker_manager/rune_solver.hpp"

#include <cmath>
#include <numeric>
#include <stdexcept>

#include <glog/logging.h>

namespace tracker_manager
{

namespace
{

// Euler (XYZ order) -> rotation matrix (rune_solver.cpp eulerToMatrix parity).
Eigen::Matrix3d eulerToMatrix(const Eigen::Vector3d & euler)
{
    const auto r = Eigen::AngleAxisd(euler[0], Eigen::Vector3d::UnitX());
    const auto p = Eigen::AngleAxisd(euler[1], Eigen::Vector3d::UnitY());
    const auto y = Eigen::AngleAxisd(euler[2], Eigen::Vector3d::UnitZ());
    return (y * p * r).matrix();
}

}  // namespace

RuneSolver::RuneSolver(const Params & params, const cv::Mat & camera_matrix,
                       const cv::Mat & dist_coeffs)
    : params_(params)
{
    curve_fitter = std::make_unique<CurveFitter>(MotionType::UNKNOWN);
    curve_fitter->setAutoTypeDetermined(params.auto_type_determined);

    // PnP solver (rune object points).
    std::array<double, 9> k{};
    for (int i = 0; i < 9; ++i)
        k[static_cast<size_t>(i)] = camera_matrix.at<double>(i / 3, i % 3);
    std::vector<double> d(static_cast<size_t>(dist_coeffs.cols));
    for (int i = 0; i < dist_coeffs.cols; ++i)
        d[static_cast<size_t>(i)] = dist_coeffs.at<double>(0, i);
    pnp_solver_ = std::make_unique<RunePnPSolver>(k, d);
    pnp_solver_->setObjectPoints("rune", RUNE_OBJECT_POINTS);

    // EKF for the R-tag center position [x, y, z, yaw].
    const auto f = Predict();
    const auto h = Measure();
    const auto u_q = [q = params_.ekf_q]() {
        Eigen::Matrix<double, X_N, X_N> qm = Eigen::Matrix<double, X_N, X_N>::Zero();
        qm.diagonal() << q[0], q[1], q[2], q[3];
        return qm;
    };
    const auto u_r = [r = params_.ekf_r](const Eigen::Matrix<double, Z_N, 1> & z) {
        (void)z;
        Eigen::Matrix<double, Z_N, Z_N> rm = Eigen::Matrix<double, Z_N, Z_N>::Zero();
        rm.diagonal() << r[0], r[1], r[2], r[3];
        return rm;
    };
    const Eigen::Matrix<double, X_N, X_N> p0 = Eigen::Matrix<double, X_N, X_N>::Identity();
    ekf_ = std::make_unique<RuneCenterEKF>(f, h, u_q, u_r, p0);
    ekf_state_ = Eigen::Vector4d::Zero();
}

void RuneSolver::reset()
{
    tracker_state = LOST;
    curve_fitter->reset();
    ekf_state_ = Eigen::Vector4d::Zero();
    last_observed_angle_ = 0.0;
    last_angle_ = 0.0;
    start_time_ = 0.0;
    last_time_ = 0.0;
}

double RuneSolver::init(const RuneTargetInput & target, const Eigen::Matrix4d & T_odom_2_camera)
{
    if (target.is_lost)
        return 0;

    try {
        const Eigen::Matrix4d T_odom_2_rune = solvePose(target, T_odom_2_camera);

        const Eigen::Vector3d t = T_odom_2_rune.block(0, 3, 3, 1);
        if (t.norm() < MIN_RUNE_DISTANCE || t.norm() > MAX_RUNE_DISTANCE)
            return 0;

        ekf_state_ = getStateFromTransform(T_odom_2_rune);
        ekf_->setState(ekf_state_);
    } catch (...) {
        LOG(WARNING) << "[TrackerManager] rune_solver init failed, exception suppressed";
        return 0;
    }

    tracker_state = DETECTING;
    const double observed_angle = getNormalAngle(target);
    const double observed_time = 0;
    curve_fitter->update(observed_time, observed_angle);

    last_observed_angle_ = observed_angle;
    last_angle_ = observed_angle;
    start_time_ = target.timestamp_sec;
    last_time_ = start_time_;

    return observed_angle;
}

double RuneSolver::update(const RuneTargetInput & target, const Eigen::Matrix4d & T_odom_2_camera)
{
    const double now_time = target.timestamp_sec;
    const double delta_time = now_time - last_time_;

    if (target.is_big_rune) {
        curve_fitter->setType(MotionType::BIG);
    } else {
        curve_fitter->setType(MotionType::SMALL);
    }

    if (!target.is_lost) {
        try {
            const Eigen::Matrix4d T_odom_2_rune = solvePose(target, T_odom_2_camera);

            const Eigen::Vector3d t = T_odom_2_rune.block(0, 3, 3, 1);
            if (t.norm() < MIN_RUNE_DISTANCE || t.norm() > MAX_RUNE_DISTANCE)
                return 0;

            const Eigen::Vector4d measurement = getStateFromTransform(T_odom_2_rune);
            ekf_->predict();
            ekf_state_ = ekf_->update(measurement);
        } catch (...) {
            LOG(WARNING) << "[TrackerManager] rune_solver update failed, exception suppressed";
            return 0;
        }

        const double observed_time = now_time - start_time_;
        const double normal_angle = getNormalAngle(target);
        const double observed_angle = getObservedAngle(normal_angle);

        curve_fitter->update(observed_time, observed_angle);

        last_time_ = now_time;
        last_angle_ = normal_angle;
        last_observed_angle_ = observed_angle;
    }

    switch (tracker_state) {
        case DETECTING: {
            if (target.is_lost && delta_time > params_.lost_time_thres) {
                tracker_state = LOST;
                curve_fitter->reset();
            } else if (curve_fitter->statusVerified()) {
                tracker_state = TRACKING;
            }
            break;
        }
        case TRACKING: {
            if (target.is_lost && delta_time > params_.lost_time_thres) {
                tracker_state = LOST;
                curve_fitter->reset();
            }
            break;
        }
        case LOST: {
            if (!target.is_lost) {
                tracker_state = DETECTING;
            }
            break;
        }
    }
    return last_observed_angle_;
}

double RuneSolver::predictTarget(Eigen::Vector3d & predicted_position, double timestamp)
{
    const double t1 = timestamp - start_time_;
    const double t0 = last_time_ - start_time_;
    const double predict_angle_diff = curve_fitter->predict(t1) - curve_fitter->predict(t0);

    predicted_position = getTargetPosition(predict_angle_diff);

    return predict_angle_diff + last_observed_angle_;
}

Eigen::Matrix4d RuneSolver::solvePose(const RuneTargetInput & target,
                                      const Eigen::Matrix4d & T_odom_2_camera)
{
    std::vector<cv::Point2f> image_points(target.pts.begin(), target.pts.end());

    cv::Mat rvec(3, 1, CV_64F), tvec(3, 1, CV_64F);
    if (pnp_solver_ && pnp_solver_->solvePnP(image_points, rvec, tvec, "rune")) {
        cv::Mat rmat;
        cv::Rodrigues(rvec, rmat);
        Eigen::Matrix3d rot;
        /* clang-format off */
        rot << rmat.at<double>(0, 0), rmat.at<double>(0, 1), rmat.at<double>(0, 2),
               rmat.at<double>(1, 0), rmat.at<double>(1, 1), rmat.at<double>(1, 2),
               rmat.at<double>(2, 0), rmat.at<double>(2, 1), rmat.at<double>(2, 2);
        /* clang-format on */

        Eigen::Matrix4d T_cam_2_rune = Eigen::Matrix4d::Identity();
        T_cam_2_rune.block(0, 0, 3, 3) = rot;
        T_cam_2_rune.block(0, 3, 3, 1) = Eigen::Vector3d(
            tvec.at<double>(0), tvec.at<double>(1), tvec.at<double>(2));

        return T_odom_2_camera * T_cam_2_rune;
    }

    throw std::runtime_error("rune PnP failed");
}

Eigen::Vector4d RuneSolver::getStateFromTransform(const Eigen::Matrix4d & transform) const
{
    const Eigen::Matrix3d R = transform.block(0, 0, 3, 3);
    double yaw = std::atan2(R(1, 0), R(0, 0));
    yaw = normalizeAngle(yaw);
    yaw = ekf_state_(3) + shortestAngularDistance(ekf_state_(3), yaw);

    Eigen::Vector4d state;
    state << transform(0, 3), transform(1, 3), transform(2, 3), yaw;
    return state;
}

double RuneSolver::getNormalAngle(const RuneTargetInput & target)
{
    const cv::Point2f center_point = target.pts[0];
    std::array<cv::Point2f, ARMOR_KEYPOINTS_NUM> armor_points{};
    for (int i = 0; i < ARMOR_KEYPOINTS_NUM; ++i)
        armor_points[static_cast<size_t>(i)] = target.pts[static_cast<size_t>(i + 1)];

    const cv::Point2f armor_center = getCenterPoint(armor_points);
    const double x_diff = armor_center.x - center_point.x;
    const double y_diff = -(armor_center.y - center_point.y);
    double normal_angle = std::atan2(y_diff, x_diff);
    normal_angle = normalizeAnglePositive(normal_angle);

    return normal_angle;
}

double RuneSolver::getObservedAngle(double normal_angle)
{
    double angle_diff = shortestAngularDistance(last_angle_, normal_angle);
    if (std::abs(angle_diff) > params_.angle_offset_thres) {
        angle_diff = normal_angle - last_angle_;
        int offset = static_cast<int>(std::round(angle_diff / DEG_72));
        angle_diff -= offset * DEG_72;
    }

    const double observed_angle = last_observed_angle_ + angle_diff;
    return observed_angle;
}

Eigen::Vector3d RuneSolver::getTargetPosition(double angle_diff) const
{
    const Eigen::Vector3d t_odom_2_rune = ekf_state_.head(3);

    const double yaw = ekf_state_(3);
    const double pitch = 0;
    const double roll = -last_angle_;
    const Eigen::Matrix3d R_odom_2_rune =
        eulerToMatrix(Eigen::Vector3d{roll, pitch, yaw});

    const Eigen::Vector3d p_rune =
        Eigen::AngleAxisd(-angle_diff, Eigen::Vector3d::UnitX()).matrix() *
        Eigen::Vector3d(0, -ARM_LENGTH, 0);

    return R_odom_2_rune * p_rune + t_odom_2_rune;
}

cv::Point2f RuneSolver::getCenterPoint(
    const std::array<cv::Point2f, ARMOR_KEYPOINTS_NUM> & armor_points) const
{
    return std::accumulate(armor_points.begin(), armor_points.end(), cv::Point2f(0, 0)) /
           ARMOR_KEYPOINTS_NUM;
}

}  // namespace tracker_manager
