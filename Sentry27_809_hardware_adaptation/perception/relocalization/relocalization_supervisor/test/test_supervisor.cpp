// Copyright 2026 HERO Sentry maintainers
// Licensed under the Apache License, Version 2.0

#include <gtest/gtest.h>

#include "relocalization_supervisor/escalation.hpp"

namespace {

using relocalization_supervisor::EscalationAction;
using relocalization_supervisor::EscalationPolicy;
using relocalization_supervisor::ServiceTriggerLimiter;

TEST(EscalationPolicy, BelowThresholdIsNoop) {
  EscalationPolicy policy(5, 10.0);
  for (int i = 0; i < 4; ++i) {
    EXPECT_EQ(policy.on_status(false, true, 100.0), EscalationAction::none);
  }
}

TEST(EscalationPolicy, AcceptedResetsCounter) {
  EscalationPolicy policy(3, 10.0);
  EXPECT_EQ(policy.on_status(false, true, 100.0), EscalationAction::none);
  EXPECT_EQ(policy.on_status(false, true, 100.0), EscalationAction::none);
  EXPECT_EQ(policy.on_status(true, true, 100.0), EscalationAction::none);
  EXPECT_EQ(policy.on_status(false, true, 100.0), EscalationAction::none);
  EXPECT_EQ(policy.on_status(false, true, 100.0), EscalationAction::none);
  EXPECT_EQ(policy.on_status(false, true, 100.0), EscalationAction::publish_seed);
}

TEST(EscalationPolicy, ThresholdTriggersWithFreshResult) {
  EscalationPolicy policy(5, 10.0);
  for (int i = 0; i < 4; ++i) {
    policy.on_status(false, true, 100.0);
  }
  EXPECT_EQ(policy.on_status(false, true, 100.0), EscalationAction::publish_seed);
}

TEST(EscalationPolicy, StaleResultBlocksEscalation) {
  EscalationPolicy policy(5, 10.0);
  for (int i = 0; i < 4; ++i) {
    policy.on_status(false, true, 100.0);
  }
  EXPECT_EQ(policy.on_status(false, false, 100.0),
            EscalationAction::blocked_no_fresh_result);
  // parked one below the threshold: the next reject triggers again
  EXPECT_EQ(policy.on_status(false, true, 100.0), EscalationAction::publish_seed);
}

TEST(EscalationPolicy, CooldownSuppressesRepeatedEscalation) {
  EscalationPolicy policy(2, 10.0);
  EXPECT_EQ(policy.on_status(false, true, 0.0), EscalationAction::none);
  EXPECT_EQ(policy.on_status(false, true, 1.0), EscalationAction::publish_seed);
  // within cooldown: parked below threshold, no second escalation
  EXPECT_EQ(policy.on_status(false, true, 2.0), EscalationAction::none);
  EXPECT_EQ(policy.on_status(false, true, 3.0), EscalationAction::none);
  // after cooldown: escalates again
  EXPECT_EQ(policy.on_status(false, true, 12.0), EscalationAction::publish_seed);
}

TEST(EscalationPolicy, EscalationResetsCounter) {
  EscalationPolicy policy(2, 0.0);
  EXPECT_EQ(policy.on_status(false, true, 100.0), EscalationAction::none);
  EXPECT_EQ(policy.on_status(false, true, 100.0), EscalationAction::publish_seed);
  EXPECT_EQ(policy.on_status(false, true, 100.0), EscalationAction::none);
  EXPECT_EQ(policy.on_status(false, true, 100.0), EscalationAction::publish_seed);
}

TEST(ServiceTriggerLimiter, BlocksRepeatedCallsUntilCooldownExpires) {
  ServiceTriggerLimiter limiter(10.0);
  EXPECT_TRUE(limiter.should_trigger(100.0));
  EXPECT_FALSE(limiter.should_trigger(101.0));
  EXPECT_FALSE(limiter.should_trigger(109.999));
  EXPECT_TRUE(limiter.should_trigger(110.0));
}

} // namespace
