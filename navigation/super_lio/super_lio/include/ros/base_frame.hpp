// Copyright 2026 HERO Sentry maintainers
// Licensed under the Apache License, Version 2.0
//
// Re-express the estimator's IMU state as the robot base_link state.
//
// The ESKF estimates the IMU pose in a gravity-aligned world whose origin is
// the IMU position at start-up. Publishing that directly as map->base_link
// put the "base" 0.70 m up at the IMU and the whole registered cloud 0.70 m
// low (floor at z = -0.70), so dog_map's height filter dropped every obstacle
// below ~0.7 m and small_gicp's ground check was off by the same amount.
//
// With T_imu_base (base_link expressed in the IMU frame), the published world
// is placed at the base_link position at start-up:
//   T_world_base = T_base_imu * T_imuworld_imu * T_imu_base
// The math files stay untouched; this is applied only at the ROS boundary.

#ifndef ROS__BASE_FRAME_HPP_
#define ROS__BASE_FRAME_HPP_

#include "basic/alias.h"

namespace LI2Sup {

struct BaseFrameExtrinsic {
  // base_link in the IMU frame: x_imu = R_ib * x_base + t_ib.
  BASIC::M3 R_ib = BASIC::M3::Identity();
  BASIC::V3 t_ib = BASIC::V3::Zero();

  bool identity() const { return R_ib.isIdentity() && t_ib.isZero(); }

  // Pose of base_link in the published world from the IMU pose.
  void basePose(const BASIC::M3& R_imu, const BASIC::V3& p_imu,
                BASIC::M3& R_base, BASIC::V3& p_base) const {
    R_base = R_ib.transpose() * R_imu * R_ib;
    p_base = R_ib.transpose() * (p_imu + R_imu * t_ib - t_ib);
  }

  // Point in the IMU-origin world -> point in the published world.
  BASIC::V3 worldPoint(const BASIC::V3& x_imu_world) const {
    return R_ib.transpose() * (x_imu_world - t_ib);
  }

  // Same as a 4x4 for pcl::transformPointCloud.
  Eigen::Matrix4f worldTransform() const {
    Eigen::Matrix4f T = Eigen::Matrix4f::Identity();
    T.block<3, 3>(0, 0) = R_ib.transpose().cast<float>();
    T.block<3, 1>(0, 3) = (-(R_ib.transpose() * t_ib)).cast<float>();
    return T;
  }

  // base_link velocity in base_link from the IMU world velocity and the IMU
  // body angular rate (lever arm included).
  BASIC::V3 baseBodyVelocity(const BASIC::M3& R_imu, const BASIC::V3& v_imu_world,
                             const BASIC::V3& w_imu_body) const {
    return R_ib.transpose() * (R_imu.transpose() * v_imu_world + w_imu_body.cross(t_ib));
  }

  // base_link angular rate in base_link.
  BASIC::V3 baseBodyAngularRate(const BASIC::V3& w_imu_body) const {
    return R_ib.transpose() * w_imu_body;
  }
};

}  // namespace LI2Sup

#endif  // ROS__BASE_FRAME_HPP_
