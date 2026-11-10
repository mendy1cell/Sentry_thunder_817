// Copyright 2026 HERO Sentry maintainers
// Licensed under the Apache License, Version 2.0
//
// Livox "no return" slots (0, 0, 0) and returns from the sensor's own mount (< 0.3 m) must be
// dropped in the lidar frame; real returns must be kept.

#include <gtest/gtest.h>

#include "lm/lidar_adapter/invalid_return.h"

using rose_nav::lm::is_invalid_return;

TEST(InvalidReturn, ExactOriginIsInvalid) {
  EXPECT_TRUE(is_invalid_return(0.0f, 0.0f, 0.0f));
  EXPECT_TRUE(is_invalid_return(-0.0f, 0.0f, -0.0f));
}

TEST(InvalidReturn, SelfReturnsInsideTheBlindZoneAreInvalid) {
  EXPECT_TRUE(is_invalid_return(1e-6f, 0.0f, 0.0f));
  EXPECT_TRUE(is_invalid_return(0.05f, -0.05f, 0.08f));
  EXPECT_TRUE(is_invalid_return(0.0f, 0.0f, -0.29f));
}

TEST(InvalidReturn, RealReturnsAreKept) {
  EXPECT_FALSE(is_invalid_return(0.31f, 0.0f, 0.0f));
  EXPECT_FALSE(is_invalid_return(1.0f, 0.0f, 0.0f));
  EXPECT_FALSE(is_invalid_return(0.0f, 0.0f, 0.5f));
  EXPECT_FALSE(is_invalid_return(0.0f, -2.5f, 0.0f));
}
