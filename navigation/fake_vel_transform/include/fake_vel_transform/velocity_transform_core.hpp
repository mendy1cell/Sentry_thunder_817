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

#ifndef FAKE_VEL_TRANSFORM__VELOCITY_TRANSFORM_CORE_HPP_
#define FAKE_VEL_TRANSFORM__VELOCITY_TRANSFORM_CORE_HPP_

#include <chrono>
#include <cstddef>
#include <cstdint>
#include <optional>
#include <string>
#include <variant>
#include <vector>

namespace fake_vel_transform {

using SteadyTime = std::chrono::steady_clock::time_point;

struct Quaternion {
  const double x;
  const double y;
  const double z;
  const double w;
};

struct TwistInput {
  const double linear_x;
  const double linear_y;
  const double linear_z;
  const double angular_x;
  const double angular_y;
  const double angular_z;
};

struct TwistOutput {
  const double linear_x;
  const double linear_y;
  const double linear_z;
  const double angular_x;
  const double angular_y;
  const double angular_z;
};

struct TransformConfig {
  const std::string map_frame;
  const std::string base_frame;
  const double max_linear;
  const double max_angular;
  const std::chrono::milliseconds command_timeout;
  const std::chrono::milliseconds reference_timeout;
  const double static_spin;
  const bool forward_input_angular_z;
  // Parent frame of the consumed odometry. Empty means "same as map_frame"
  // (no relocalization). Set to "odom" when a relocalization node owns
  // map->odom and the backend odometry drifts in the odom frame.
  const std::string odometry_frame;
  // true: legacy policy, rotate the command by (plan heading - robot yaw)
  // and require a fresh /local_plan. false: passthrough, the input is
  // already in base_link (the MPC rotates world->base_link with the same
  // LIO yaw), so only limits and stale/invalid gates apply. Library callers
  // keep the legacy default; the node defaults to passthrough.
  const bool plan_heading_rotation{true};
};

enum class TransformConfigError : std::uint8_t {
  invalid_frame,
  invalid_limit,
  invalid_timeout,
  invalid_spin
};

using TransformConfigResult =
    std::variant<TransformConfig, TransformConfigError>;

enum class TransformStatus : std::uint8_t {
  ready,
  missing_command,
  missing_odometry,
  missing_plan,
  stale_command,
  stale_odometry,
  stale_plan,
  invalid_command,
  invalid_odometry,
  invalid_plan,
  invalid_spin,
  stale_spin
};

struct TransformEvaluation {
  const TwistOutput output;
  const TransformStatus status;
};

TransformConfigResult make_transform_config(const TransformConfig &config);

class VelocityTransformCore {
public:
  explicit VelocityTransformCore(TransformConfig config);

  static std::optional<std::size_t> plan_reference_index(std::size_t size);
  void update_command(const TwistInput &command, SteadyTime received_at);
  void update_odometry(const std::string &header_frame,
                       const std::string &child_frame,
                       const Quaternion &orientation, SteadyTime received_at);
  void update_plan(const std::string &header_frame,
                   const std::vector<Quaternion> &orientations,
                   SteadyTime received_at);
  void update_plan_reference(const std::string &header_frame,
                             std::size_t pose_count,
                             const Quaternion &orientation,
                             SteadyTime received_at);
  void update_spin(double spin);
  void update_spin(double spin, SteadyTime received_at);
  TransformEvaluation evaluate(SteadyTime now) const;

private:
  struct TimedCommand {
    const TwistInput value;
    const SteadyTime received_at;
    const bool valid;
  };

  struct TimedYaw {
    const double value;
    const SteadyTime received_at;
    const bool valid;
  };

  const TransformConfig config_;
  std::optional<TimedCommand> command_;
  std::optional<TimedYaw> odometry_;
  std::optional<TimedYaw> plan_;
  double dynamic_spin_{0.0};
  bool spin_valid_{true};
  std::optional<SteadyTime> spin_received_at_;
};

} // namespace fake_vel_transform

#endif
