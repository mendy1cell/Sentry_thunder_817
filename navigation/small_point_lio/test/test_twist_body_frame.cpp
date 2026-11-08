// Copyright 2026 HERO Sentry maintainers
// Licensed under the Apache License, Version 2.0
//
// Pins the frame contract of the published odometry twist: nav_msgs/Odometry
// expresses twist in child_frame_id (base_link), while the ESKF velocity state
// is world-frame. The publisher converts with q^-1 * v_world; consumers (MPC,
// MINCO) rotate back with the pose yaw. This test checks that the round trip
// recovers the world velocity at every yaw, i.e. no double rotation.

#include <gtest/gtest.h>

#include <cmath>

#include <Eigen/Geometry>

namespace {

// Same expression as SmallPointLIO::publish_output (static-extrinsic branch).
Eigen::Vector3d publishedTwist(const Eigen::Quaterniond &orientation,
                               const Eigen::Vector3d &velocity_world) {
  return orientation.conjugate() * velocity_world;
}

// What hero_mpc_controller / pb_minco_smoother do with the received twist.
Eigen::Vector2d consumerWorldVelocity(const double yaw,
                                      const Eigen::Vector3d &twist) {
  return {std::cos(yaw) * twist.x() - std::sin(yaw) * twist.y(),
          std::sin(yaw) * twist.x() + std::cos(yaw) * twist.y()};
}

TEST(TwistBodyFrame, ConsumersRecoverWorldVelocityAtAnyYaw) {
  // Given: a robot moving +x in the world while base_link (the gimbal) yaws.
  const Eigen::Vector3d velocity_world(0.5, 0.0, 0.0);
  for (const double yaw : {0.0, 0.5, 1.0472, 1.5708, -2.5, 3.0}) {
    SCOPED_TRACE(yaw);
    const Eigen::Quaterniond orientation(
        Eigen::AngleAxisd(yaw, Eigen::Vector3d::UnitZ()));

    // When: the twist is published and then consumed downstream.
    const auto twist = publishedTwist(orientation, velocity_world);
    const auto recovered = consumerWorldVelocity(yaw, twist);

    // Then: the consumer sees the true world velocity, independent of yaw.
    EXPECT_NEAR(recovered.x(), 0.5, 1e-9);
    EXPECT_NEAR(recovered.y(), 0.0, 1e-9);
  }
}

TEST(TwistBodyFrame, BodyTwistIsForwardWhenBaseFacesTheMotion) {
  // Given: base_link yawed 90 deg left and the robot moving +y in the world.
  const Eigen::Quaterniond orientation(
      Eigen::AngleAxisd(M_PI / 2.0, Eigen::Vector3d::UnitZ()));
  const Eigen::Vector3d velocity_world(0.0, 0.8, 0.0);

  // When: the twist is published.
  const auto twist = publishedTwist(orientation, velocity_world);

  // Then: in base_link the motion is straight ahead (+x).
  EXPECT_NEAR(twist.x(), 0.8, 1e-9);
  EXPECT_NEAR(twist.y(), 0.0, 1e-9);
  EXPECT_NEAR(twist.z(), 0.0, 1e-9);
}

}  // namespace
