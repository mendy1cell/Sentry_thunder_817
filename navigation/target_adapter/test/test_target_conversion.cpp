// Copyright 2026 HERO Sentry maintainers
// Licensed under the Apache License, Version 2.0
//
// Fixture-exact unit tests for the target_adapter conversion core:
// transform math (identity / translation / rotation) and fail-closed
// validation (not tracking, empty frame, non-finite position, stale stamp).

#include <limits>
#include <optional>

#include <gtest/gtest.h>
#include <geometry_msgs/msg/point.hpp>
#include <geometry_msgs/msg/transform_stamped.hpp>

#include "target_adapter/target_conversion.hpp"

namespace {

using target_adapter::RejectionReason;
using target_adapter::TargetSample;
using target_adapter::rejection_reason_name;
using target_adapter::transform_point;
using target_adapter::validate_sample;

constexpr double kNsPerSecond = 1e9;
constexpr std::int64_t kNow = 1'700'000'000'000'000'000LL;

geometry_msgs::msg::TransformStamped identity_transform() {
  geometry_msgs::msg::TransformStamped transform;
  transform.header.frame_id = "base_link";
  transform.child_frame_id = "vision_odom";
  transform.transform.rotation.w = 1.0;
  return transform;
}

geometry_msgs::msg::TransformStamped translated_transform() {
  auto transform = identity_transform();
  transform.transform.translation.x = 2.0;
  transform.transform.translation.y = -1.0;
  transform.transform.translation.z = 0.25;
  return transform;
}

geometry_msgs::msg::TransformStamped yaw90_transform() {
  // +90 degrees about z: (x, y) -> (-y, x)
  auto transform = translated_transform();
  transform.transform.rotation.z = 0.7071067811865476;
  transform.transform.rotation.w = 0.7071067811865476;
  return transform;
}

geometry_msgs::msg::Point point(double x, double y, double z) {
  geometry_msgs::msg::Point value;
  value.x = x;
  value.y = y;
  value.z = z;
  return value;
}

TargetSample valid_sample() {
  TargetSample sample;
  sample.tracking = true;
  sample.frame_id = "vision_odom";
  sample.stamp_ns = kNow - 100'000'000LL;  // 0.1 s old
  sample.id = "3";
  sample.position = point(1.0, 2.0, 0.5);
  return sample;
}

void expect_point(const geometry_msgs::msg::Point& actual, double x, double y,
                  double z) {
  EXPECT_NEAR(actual.x, x, 1e-9);
  EXPECT_NEAR(actual.y, y, 1e-9);
  EXPECT_NEAR(actual.z, z, 1e-9);
}

}  // namespace

TEST(TransformPointTest, IdentityKeepsPointExactly) {
  const auto transformed = transform_point(point(1.0, 2.0, 0.5),
                                           identity_transform());
  expect_point(transformed, 1.0, 2.0, 0.5);
}

TEST(TransformPointTest, PureTranslationShiftsPoint) {
  const auto transformed = transform_point(point(1.0, 2.0, 0.5),
                                           translated_transform());
  expect_point(transformed, 3.0, 1.0, 0.75);
}

TEST(TransformPointTest, YawRotationComposesWithTranslation) {
  // R(+90 deg) * (1, 2, 0.5) + (2, -1, 0.25) = (-2, 1, 0.5) + (2, -1, 0.25)
  const auto transformed =
      transform_point(point(1.0, 2.0, 0.5), yaw90_transform());
  expect_point(transformed, 0.0, 0.0, 0.75);
}

TEST(ValidateSampleTest, AcceptsFreshFiniteTrackingSample) {
  EXPECT_EQ(validate_sample(valid_sample(), kNow, 1.0), std::nullopt);
}

TEST(ValidateSampleTest, RejectsNotTracking) {
  auto sample = valid_sample();
  sample.tracking = false;
  EXPECT_EQ(validate_sample(sample, kNow, 1.0),
            RejectionReason::not_tracking);
}

TEST(ValidateSampleTest, RejectsEmptyFrameId) {
  auto sample = valid_sample();
  sample.frame_id.clear();
  EXPECT_EQ(validate_sample(sample, kNow, 1.0), RejectionReason::empty_frame);
}

TEST(ValidateSampleTest, RejectsNaNPosition) {
  auto sample = valid_sample();
  sample.position.x = std::numeric_limits<double>::quiet_NaN();
  EXPECT_EQ(validate_sample(sample, kNow, 1.0),
            RejectionReason::non_finite_position);
}

TEST(ValidateSampleTest, RejectsInfinitePosition) {
  auto sample = valid_sample();
  sample.position.y = std::numeric_limits<double>::infinity();
  EXPECT_EQ(validate_sample(sample, kNow, 1.0),
            RejectionReason::non_finite_position);
}

TEST(ValidateSampleTest, RejectsStaleStamp) {
  auto sample = valid_sample();
  sample.stamp_ns = kNow - static_cast<std::int64_t>(2.0 * kNsPerSecond);
  EXPECT_EQ(validate_sample(sample, kNow, 1.0), RejectionReason::stale_stamp);
}

TEST(ValidateSampleTest, AcceptsStampAtStaleBoundary) {
  auto sample = valid_sample();
  sample.stamp_ns = kNow - static_cast<std::int64_t>(0.5 * kNsPerSecond);
  EXPECT_EQ(validate_sample(sample, kNow, 1.0), std::nullopt);
}

TEST(ValidateSampleTest, AcceptsSlightlyFutureStamp) {
  auto sample = valid_sample();
  sample.stamp_ns = kNow + 50'000'000LL;  // 50 ms in the future (clock skew)
  EXPECT_EQ(validate_sample(sample, kNow, 1.0), std::nullopt);
}

TEST(RejectionReasonNameTest, NamesAreStable) {
  EXPECT_STREQ(rejection_reason_name(RejectionReason::not_tracking),
               "not_tracking");
  EXPECT_STREQ(rejection_reason_name(RejectionReason::empty_frame),
               "empty_frame");
  EXPECT_STREQ(rejection_reason_name(RejectionReason::non_finite_position),
               "non_finite_position");
  EXPECT_STREQ(rejection_reason_name(RejectionReason::stale_stamp),
               "stale_stamp");
}
