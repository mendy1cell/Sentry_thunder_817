// Copyright 2025 Lihan Chen
//
// Licensed under the Apache License, Version 2.0 (the "License");
// you may not use this file except in compliance with the License.
// You may obtain a copy of the License at
//
//     http://www.apache.org/licenses/LICENSE-2.0
//
// Unless required by applicable law or agreed to in writing, software
// distributed under the License is distributed on an "AS IS" BASIS,
// WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
// See the License for the specific language governing permissions and
// limitations under the License.

#include "fake_vel_transform/velocity_transform_core.hpp"

#include <algorithm>
#include <cctype>
#include <cmath>
#include <limits>
#include <utility>

namespace fake_vel_transform {
namespace {

constexpr double kMaximumLinear = 2.4;
constexpr double kMaximumAngular = 8.0;  // was 2.8; matches the bridge hard limit
constexpr double kQuaternionNormTolerance = 1e-6;
const double kQuaternionNormLower =
    std::nextafter(1.0 - kQuaternionNormTolerance, 0.0);
const double kQuaternionNormUpper = std::nextafter(
    1.0 + kQuaternionNormTolerance, std::numeric_limits<double>::infinity());

TwistOutput zero_output() { return {0.0, 0.0, 0.0, 0.0, 0.0, 0.0}; }

TransformEvaluation fault(const TransformStatus status) {
  return {zero_output(), status};
}

bool normalized_frame(const std::string &frame) {
  if (frame.empty() || frame.front() == '/' || frame.back() == '/' ||
      frame.find("//") != std::string::npos ||
      frame.find('.') != std::string::npos) {
    return false;
  }
  return std::all_of(frame.begin(), frame.end(), [](const unsigned char value) {
    return std::isalnum(value) != 0 || value == '_' || value == '/';
  });
}

std::optional<double> quaternion_yaw(const Quaternion &quaternion) {
  const double largest =
      std::max({std::fabs(quaternion.x), std::fabs(quaternion.y),
                std::fabs(quaternion.z), std::fabs(quaternion.w)});
  if (!std::isfinite(largest) || largest < kQuaternionNormLower / 2.0 ||
      largest > kQuaternionNormUpper) {
    return std::nullopt;
  }
  const double norm = std::hypot(std::hypot(quaternion.x, quaternion.y),
                                 std::hypot(quaternion.z, quaternion.w));
  if (!std::isfinite(norm) || norm < kQuaternionNormLower ||
      norm > kQuaternionNormUpper) {
    return std::nullopt;
  }
  const double x = quaternion.x / norm;
  const double y = quaternion.y / norm;
  const double z = quaternion.z / norm;
  const double w = quaternion.w / norm;
  const double result =
      std::atan2(2.0 * (w * z + x * y), 1.0 - 2.0 * (y * y + z * z));
  if (!std::isfinite(result)) {
    return std::nullopt;
  }
  return result;
}

bool finite_command(const TwistInput &command) {
  return std::isfinite(command.linear_x) && std::isfinite(command.linear_y) &&
         std::isfinite(command.linear_z) && std::isfinite(command.angular_x) &&
         std::isfinite(command.angular_y) && std::isfinite(command.angular_z);
}

} // namespace

TransformConfigResult make_transform_config(const TransformConfig &config) {
  if (!normalized_frame(config.map_frame) ||
      !normalized_frame(config.base_frame) ||
      config.map_frame == config.base_frame) {
    return TransformConfigError::invalid_frame;
  }
  const std::string odometry_frame =
      config.odometry_frame.empty() ? config.map_frame : config.odometry_frame;
  if (!normalized_frame(odometry_frame) ||
      odometry_frame == config.base_frame) {
    return TransformConfigError::invalid_frame;
  }
  if (!std::isfinite(config.max_linear) || config.max_linear <= 0.0 ||
      config.max_linear > kMaximumLinear ||
      !std::isfinite(config.max_angular) || config.max_angular <= 0.0 ||
      config.max_angular > kMaximumAngular) {
    return TransformConfigError::invalid_limit;
  }
  if (config.command_timeout < std::chrono::milliseconds(1) ||
      config.reference_timeout < std::chrono::milliseconds(1)) {
    return TransformConfigError::invalid_timeout;
  }
  if (!std::isfinite(config.static_spin) ||
      std::fabs(config.static_spin) > config.max_angular) {
    return TransformConfigError::invalid_spin;
  }
  return TransformConfig{config.map_frame,      config.base_frame,
                         config.max_linear,     config.max_angular,
                         config.command_timeout, config.reference_timeout,
                         config.static_spin,    config.forward_input_angular_z,
                         odometry_frame,        config.plan_heading_rotation};
}

namespace {
TransformConfig materialize_frames(TransformConfig config) {
  if (config.odometry_frame.empty()) {
    return TransformConfig{config.map_frame,       config.base_frame,
                           config.max_linear,      config.max_angular,
                           config.command_timeout, config.reference_timeout,
                           config.static_spin,     config.forward_input_angular_z,
                           config.map_frame,       config.plan_heading_rotation};
  }
  return config;
}
} // namespace

VelocityTransformCore::VelocityTransformCore(TransformConfig config)
    : config_(materialize_frames(std::move(config))),
      dynamic_spin_(config_.static_spin) {}

std::optional<std::size_t>
VelocityTransformCore::plan_reference_index(const std::size_t size) {
  if (size == 0U) {
    return std::nullopt;
  }
  return std::min(size / 4U, size - 1U);
}

void VelocityTransformCore::update_command(const TwistInput &command,
                                           const SteadyTime received_at) {
  command_.emplace(TimedCommand{command, received_at, finite_command(command)});
}

void VelocityTransformCore::update_odometry(const std::string &header_frame,
                                            const std::string &child_frame,
                                            const Quaternion &orientation,
                                            const SteadyTime received_at) {
  const auto yaw = quaternion_yaw(orientation);
  const bool valid = header_frame == config_.odometry_frame &&
                     child_frame == config_.base_frame && yaw.has_value();
  odometry_.emplace(TimedYaw{yaw.value_or(0.0), received_at, valid});
}

void VelocityTransformCore::update_plan(
    const std::string &header_frame,
    const std::vector<Quaternion> &orientations, const SteadyTime received_at) {
  const auto index = plan_reference_index(orientations.size());
  if (index) {
    update_plan_reference(header_frame, orientations.size(),
                          orientations[*index], received_at);
    return;
  }
  plan_.emplace(TimedYaw{0.0, received_at, false});
}

void VelocityTransformCore::update_plan_reference(
    const std::string &header_frame, const std::size_t pose_count,
    const Quaternion &orientation, const SteadyTime received_at) {
  const auto yaw = quaternion_yaw(orientation);
  const bool valid =
      pose_count > 0U && header_frame == config_.map_frame && yaw.has_value();
  plan_.emplace(TimedYaw{yaw.value_or(0.0), received_at, valid});
}

void VelocityTransformCore::update_spin(const double spin) {
  spin_valid_ = std::isfinite(spin);
  if (spin_valid_) {
    dynamic_spin_ = std::clamp(spin, -config_.max_angular, config_.max_angular);
  }
}

void VelocityTransformCore::update_spin(const double spin, const SteadyTime received_at) {
  update_spin(spin);
  spin_received_at_ = received_at;
}

TransformEvaluation
VelocityTransformCore::evaluate(const SteadyTime now) const {
  if (!command_) {
    return fault(TransformStatus::missing_command);
  }
  if (!odometry_) {
    return fault(TransformStatus::missing_odometry);
  }
  const bool rotate = config_.plan_heading_rotation;
  if (rotate && !plan_) {
    return fault(TransformStatus::missing_plan);
  }
  if (!command_->valid) {
    return fault(TransformStatus::invalid_command);
  }
  if (!odometry_->valid) {
    return fault(TransformStatus::invalid_odometry);
  }
  if (rotate && !plan_->valid) {
    return fault(TransformStatus::invalid_plan);
  }
  if (!spin_valid_) {
    return fault(TransformStatus::invalid_spin);
  }
  if (spin_received_at_ && dynamic_spin_ != 0.0 &&
      now - *spin_received_at_ >= std::chrono::milliseconds(250)) {
    return fault(TransformStatus::stale_spin);
  }
  if (now - command_->received_at >= config_.command_timeout) {
    return fault(TransformStatus::stale_command);
  }
  if (now - odometry_->received_at >= config_.reference_timeout) {
    return fault(TransformStatus::stale_odometry);
  }
  if (rotate && now - plan_->received_at >= config_.reference_timeout) {
    return fault(TransformStatus::stale_plan);
  }

  // Passthrough keeps angle_diff = 0, so the rotation below is the identity.
  const double angle_diff =
      rotate ? -(plan_->value - odometry_->value) : 0.0;
  double bounded_x = command_->value.linear_x;
  double bounded_y = command_->value.linear_y;
  const double largest = std::max(std::fabs(bounded_x), std::fabs(bounded_y));
  if (largest > 0.0) {
    const double unit_x = bounded_x / largest;
    const double unit_y = bounded_y / largest;
    const double unit_norm = std::hypot(unit_x, unit_y);
    if (largest > config_.max_linear / unit_norm) {
      const double scale = config_.max_linear / unit_norm;
      bounded_x = unit_x * scale;
      bounded_y = unit_y * scale;
    }
  }
  const double output_x =
      bounded_x * std::cos(angle_diff) + bounded_y * std::sin(angle_diff);
  const double output_y =
      -bounded_x * std::sin(angle_diff) + bounded_y * std::cos(angle_diff);
  const double forwarded =
      config_.forward_input_angular_z ? command_->value.angular_z : 0.0;
  double output_angular = 0.0;
  if (forwarded >= config_.max_angular - dynamic_spin_) {
    output_angular = config_.max_angular;
  } else if (forwarded <= -config_.max_angular - dynamic_spin_) {
    output_angular = -config_.max_angular;
  } else {
    output_angular = forwarded + dynamic_spin_;
  }
  return {{output_x, output_y, 0.0, 0.0, 0.0, output_angular},
          TransformStatus::ready};
}

} // namespace fake_vel_transform
