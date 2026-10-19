// Copyright 2026 HERO Sentry maintainers
// Licensed under the Apache License, Version 2.0
//
// base_link re-expression of the super_lio IMU state (ros/base_frame.hpp).

#include <gtest/gtest.h>

#include <cmath>

#include <Eigen/Geometry>

#include "ros/base_frame.hpp"

namespace {

using BASIC::M3;
using BASIC::V3;
using LI2Sup::BaseFrameExtrinsic;

// IMU at base_link (-0.011, -0.02329, 0.70412), identity rotation (sentry27).
BaseFrameExtrinsic sentry27() {
  BaseFrameExtrinsic extrinsic;
  const V3 t_bi(-0.011f, -0.02329f, 0.70412f);
  extrinsic.R_ib = M3::Identity();
  extrinsic.t_ib = -t_bi;
  return extrinsic;
}

M3 yaw(float angle) {
  return Eigen::AngleAxisf(angle, V3::UnitZ()).toRotationMatrix();
}

TEST(BaseFrame, StartPoseIsTheWorldOriginAndFloorIsAtZero) {
  const BaseFrameExtrinsic extrinsic = sentry27();
  M3 R_base;
  V3 p_base;
  // At start-up the ESKF reports the IMU at its own origin.
  extrinsic.basePose(M3::Identity(), V3::Zero(), R_base, p_base);
  EXPECT_LT(p_base.norm(), 1e-6f);
  EXPECT_TRUE(R_base.isIdentity(1e-6f));
  // A floor point directly under the IMU, 0.70412 m below it, lands at z 0.
  const V3 floor_in_imu_world(0.011f, 0.02329f, -0.70412f);
  EXPECT_NEAR(extrinsic.worldPoint(floor_in_imu_world).z(), 0.0f, 1e-6f);
}

TEST(BaseFrame, PoseStaysConsistentWithTheCloudAfterMotion) {
  const BaseFrameExtrinsic extrinsic = sentry27();
  // Base moved 2 m forward and yawed 90 deg: the IMU sits on top of it.
  const M3 R_imu = yaw(1.5707963f);
  const V3 base_motion(2.0f, 0.5f, 0.0f);
  const V3 t_bi = -extrinsic.t_ib;
  const V3 p_imu = base_motion + R_imu * t_bi - t_bi;
  M3 R_base;
  V3 p_base;
  extrinsic.basePose(R_imu, p_imu, R_base, p_base);
  EXPECT_NEAR((p_base - base_motion).norm(), 0.0f, 1e-5f);
  EXPECT_TRUE(R_base.isApprox(R_imu, 1e-6f));
  // A point fixed relative to the base is mapped identically by the pose and
  // by the cloud transform.
  const V3 point_in_base(1.0f, 0.0f, 0.3f);
  const V3 via_pose = R_base * point_in_base + p_base;
  const V3 point_in_imu_world = R_imu * (point_in_base - t_bi) + p_imu;
  EXPECT_NEAR((extrinsic.worldPoint(point_in_imu_world) - via_pose).norm(), 0.0f, 1e-5f);
  const Eigen::Vector4f homogeneous(point_in_imu_world.x(), point_in_imu_world.y(),
                                    point_in_imu_world.z(), 1.0f);
  EXPECT_NEAR(((extrinsic.worldTransform() * homogeneous).head<3>() - via_pose).norm(), 0.0f,
              1e-5f);
}

TEST(BaseFrame, VelocityIncludesLeverArmAndAngularRateIsPublished) {
  const BaseFrameExtrinsic extrinsic = sentry27();
  // Pure yaw at 1 rad/s with the IMU 1.1 cm behind / 2.3 cm right of base.
  const V3 w(0.0f, 0.0f, 1.0f);
  const V3 v_imu_world = w.cross(-extrinsic.t_ib);  // base itself is still
  const V3 v_base = extrinsic.baseBodyVelocity(M3::Identity(), v_imu_world, w);
  EXPECT_NEAR(v_base.norm(), 0.0f, 1e-6f);
  EXPECT_NEAR(extrinsic.baseBodyAngularRate(w).z(), 1.0f, 1e-6f);
}

TEST(BaseFrame, ZeroExtrinsicKeepsUpstreamOutput) {
  const BaseFrameExtrinsic extrinsic;
  EXPECT_TRUE(extrinsic.identity());
  M3 R_base;
  V3 p_base;
  extrinsic.basePose(yaw(0.4f), V3(1.0f, 2.0f, 3.0f), R_base, p_base);
  EXPECT_TRUE(R_base.isApprox(yaw(0.4f)));
  EXPECT_TRUE(p_base.isApprox(V3(1.0f, 2.0f, 3.0f)));
}

}  // namespace
