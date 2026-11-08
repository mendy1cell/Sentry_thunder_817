// Copyright 2026 HERO Sentry maintainers
// Licensed under the Apache License, Version 2.0
//
// Host-side adaptation of the chassis Twist to the MCU firmware's real conventions.
//
// Measured on the sentry27 car (2026-11-08):
//  * Axes. The gimbal-board firmware drives the chassis with vx/vy taken straight from the 0xA4 Twist in
//    auto mode, but its RC mapping (chassis_task.h) shows +vx = body LEFT and -vy = body FORWARD. A ROS
//    command "forward" (x>0) therefore made the car go left. (x, y) -> (y, -x) is a clockwise rotation of
//    90 degrees.
//  * Gain. The firmware multiplies the auto-mode linear velocity by 0.2 (chassis_task.c); IMU centripetal
//    acceleration of a spinning car measured k ~ 0.17 actual/commanded speed.
//
// The preferred fix is in the firmware. Until the board is re-flashed these two values compensate for it
// without touching the planner, the contract topics or the profile speed caps: the limit check in the
// encoder still runs on the *uncompensated* command (the limits are scaled by the same gain).
//
// Defaults are identity (gain 1, rotation 0). MUST be reset to identity when the firmware is fixed.

#ifndef SENTRY_HARDWARE_BRIDGE__CHASSIS_CALIBRATION_HPP_
#define SENTRY_HARDWARE_BRIDGE__CHASSIS_CALIBRATION_HPP_

#include <cmath>

#include "sentry_hardware_bridge/encoder.hpp"
#include "sentry_hardware_bridge/packets.hpp"

namespace sentry_hardware_bridge {

struct ChassisCalibration {
  double linear_gain{1.0};
  double rotation_rad{0.0};  // counter-clockwise; applied to (linear.x, linear.y) before the gain

  bool is_identity() const noexcept {
    return linear_gain == 1.0 && rotation_rad == 0.0;
  }
};

// Accepted ranges. A gain this large would be a mistake rather than a calibration, and the firmware itself
// scales by 0.2, so 5x is the intended value.
constexpr double kMaximumLinearGain = 6.0;
constexpr double kMinimumLinearGain = 0.1;

inline bool valid(const ChassisCalibration &c) noexcept {
  return std::isfinite(c.linear_gain) && std::isfinite(c.rotation_rad) &&
         c.linear_gain >= kMinimumLinearGain &&
         c.linear_gain <= kMaximumLinearGain &&
         std::fabs(c.rotation_rad) <= 3.15;
}

// Non-finite inputs stay non-finite so the encoder rejects them exactly like before.
inline ChassisTwist calibrate(const ChassisTwist &command,
                              const ChassisCalibration &c) {
  if (c.is_identity()) {
    return command;
  }
  double cs = std::cos(c.rotation_rad);
  double sn = std::sin(c.rotation_rad);
  // cos(pi/2) is 6e-17, not 0: snap so a +/-90 degree swap of axes stays exact on the wire.
  if (std::fabs(cs) < 1e-12) {
    cs = 0.0;
  }
  if (std::fabs(sn) < 1e-12) {
    sn = 0.0;
  }
  const double x = command.linear_x.value;
  const double y = command.linear_y.value;
  // "+ 0.0" turns a negative zero into +0 so exact-zero commands encode as the watchdog zero does.
  const float out_x = static_cast<float>((x * cs - y * sn) * c.linear_gain + 0.0);
  const float out_y = static_cast<float>((x * sn + y * cs) * c.linear_gain + 0.0);
  return ChassisTwist{{out_x},
                      {out_y},
                      command.linear_z,
                      command.angular_x,
                      command.angular_y,
                      command.angular_z};
}

// The encoder's per-component limits (symmetric boxes) apply to the value after calibration, so scale
// them by the gain: |g * v| <= g * L  <=>  |v| <= L. A rotation of a vector whose magnitude is within the
// profile cap keeps every component inside the original box.
inline ComponentLimit scaled(const ComponentLimit &limit, double gain) {
  return ComponentLimit{static_cast<float>(limit.minimum * gain),
                        static_cast<float>(limit.maximum * gain)};
}

}  // namespace sentry_hardware_bridge

#endif  // SENTRY_HARDWARE_BRIDGE__CHASSIS_CALIBRATION_HPP_
