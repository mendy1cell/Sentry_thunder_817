// Copyright 2026 HERO Sentry maintainers
// Licensed under the Apache License, Version 2.0
//
// Livox "no return" slots are points at exactly (0, 0, 0); they must be dropped,
// real returns (even very close or on an axis) must be kept.

#include <gtest/gtest.h>

#include "lm/lidar_adapter/invalid_return.h"

using rose_nav::lm::is_invalid_return;

TEST(InvalidReturn, ExactOriginIsInvalid) {
  EXPECT_TRUE(is_invalid_return(0.0f, 0.0f, 0.0f));
  EXPECT_TRUE(is_invalid_return(-0.0f, 0.0f, -0.0f));
}

TEST(InvalidReturn, RealReturnsAreKept) {
  EXPECT_FALSE(is_invalid_return(1.0f, 0.0f, 0.0f));
  EXPECT_FALSE(is_invalid_return(0.0f, 0.0f, 0.3f));
  EXPECT_FALSE(is_invalid_return(0.0f, -2.5f, 0.0f));
  EXPECT_FALSE(is_invalid_return(1e-6f, 0.0f, 0.0f));
}
