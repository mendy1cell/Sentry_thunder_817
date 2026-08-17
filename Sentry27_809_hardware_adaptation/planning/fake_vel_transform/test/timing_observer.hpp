// Copyright 2026 HERO Sentry maintainers
// Licensed under the Apache License, Version 2.0

#ifndef FAKE_VEL_TRANSFORM__TEST__TIMING_OBSERVER_HPP_
#define FAKE_VEL_TRANSFORM__TEST__TIMING_OBSERVER_HPP_

#include <cstdint>

#include "fake_vel_transform/velocity_transform_core.hpp"

namespace fake_vel_transform::test {

enum class InputKind : std::uint8_t { command, odometry, plan };

struct InputReceipt {
  const InputKind input;
  const SteadyTime received_at;
};

struct Publication {
  const SteadyTime invoked_at;
  const TransformStatus status;
  const TwistOutput output;
};

class TimingObserver {
public:
  virtual ~TimingObserver() = default;
  virtual void input_received(const InputReceipt &event) = 0;
  virtual void publication_invoked(const Publication &event) = 0;
};

void set_timing_observer(TimingObserver *observer);

} // namespace fake_vel_transform::test

#endif
