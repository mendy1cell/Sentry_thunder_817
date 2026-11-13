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

#include "fake_vel_transform/fake_vel_transform.hpp"

#include <chrono>
#include <memory>
#include <optional>
#include <utility>

#include <example_interfaces/msg/float32.hpp>
#include <example_interfaces/msg/bool.hpp>
#include <geometry_msgs/msg/twist.hpp>
#include <nav_msgs/msg/odometry.hpp>
#include <nav_msgs/msg/path.hpp>

#include "fake_vel_transform/profile_config.hpp"
#include "fake_vel_transform/velocity_transform_core.hpp"
#include "node_config.hpp"
#include "single_instance_lock.hpp"

#ifdef FAKE_VEL_TRANSFORM_TEST_TIMING
#include "timing_observer.hpp"
#endif

namespace fake_vel_transform {
namespace {

constexpr char kInputTopic[] = "/control/nav_cmd_vel";
constexpr char kOutputTopic[] = "/control/chassis_cmd_vel";
constexpr char kOdometryTopic[] = "/localization/odometry";
constexpr char kPlanTopic[] = "/local_plan";
constexpr char kSpinTopic[] = "/control/spin_cmd";
constexpr char kGuardIdleTopic[] = "/control/guard_idle";
constexpr auto kWatchdogPeriod = std::chrono::milliseconds(10);
constexpr auto kDeadlineAdvance = std::chrono::milliseconds(5);

#ifdef FAKE_VEL_TRANSFORM_TEST_TIMING
test::TimingObserver *timing_observer = nullptr;
#endif

geometry_msgs::msg::Twist message(const TwistOutput &output) {
  geometry_msgs::msg::Twist result;
  result.linear.x = output.linear_x;
  result.linear.y = output.linear_y;
  result.linear.z = output.linear_z;
  result.angular.x = output.angular_x;
  result.angular.y = output.angular_y;
  result.angular.z = output.angular_z;
  return result;
}

Quaternion orientation(const geometry_msgs::msg::Quaternion &input) {
  return {input.x, input.y, input.z, input.w};
}

} // namespace

#ifdef FAKE_VEL_TRANSFORM_TEST_TIMING
void test::set_timing_observer(TimingObserver *observer) {
  timing_observer = observer;
}
#endif

class FakeVelTransformNode::Impl {
public:
  Impl(rclcpp::Node &node, const RuntimeConfig &config,
       SingleInstanceLock ownership)
      : node_(node), ownership_(std::move(ownership)), core_(config.transform),
        command_timeout_(config.transform.command_timeout),
        reference_timeout_(config.transform.reference_timeout) {
    callback_group_ = node_.create_callback_group(
        rclcpp::CallbackGroupType::MutuallyExclusive);
    rclcpp::PublisherOptions publisher_options;
    publisher_options.callback_group = callback_group_;
    publisher_options.event_callbacks.matched_callback =
        [this](const rclcpp::MatchedInfo &match) {
          if (match.current_count_change > 0) {
            publish(core_.evaluate(std::chrono::steady_clock::now()), false,
                    true);
          }
        };
    publisher_ = node_.create_publisher<geometry_msgs::msg::Twist>(
        kOutputTopic, rclcpp::QoS(10).reliable(), publisher_options);
    rclcpp::SubscriptionOptions options;
    options.callback_group = callback_group_;
    command_subscription_ =
        node_.create_subscription<geometry_msgs::msg::Twist>(
            kInputTopic, rclcpp::QoS(10).reliable(),
            [this](const geometry_msgs::msg::Twist &input) { command(input); },
            options);
    odometry_subscription_ = node_.create_subscription<nav_msgs::msg::Odometry>(
        kOdometryTopic, rclcpp::QoS(10).reliable(),
        [this](const nav_msgs::msg::Odometry &input) { odometry(input); },
        options);
    // Passthrough mode never reads the plan, so it must not wait on one.
    if (config.transform.plan_heading_rotation) {
      plan_subscription_ = node_.create_subscription<nav_msgs::msg::Path>(
          kPlanTopic, rclcpp::QoS(10).reliable(),
          [this](const nav_msgs::msg::Path &input) { plan(input); }, options);
    }
    spin_subscription_ =
        node_.create_subscription<example_interfaces::msg::Float32>(
            kSpinTopic, rclcpp::QoS(10).reliable(),
            [this](const example_interfaces::msg::Float32 &input) {
              spin(input);
            },
            options);
    idle_subscription_ = node_.create_subscription<example_interfaces::msg::Bool>(
        kGuardIdleTopic, rclcpp::QoS(1).reliable(),
        [this](const example_interfaces::msg::Bool &input) {
          const bool was_idle = guard_idle_;
          guard_idle_ = input.data;
          idle_received_at_ = std::chrono::steady_clock::now();
          if (was_idle && !guard_idle_) {
            idle_override_active_ = false;
            // Do not retain the synthetic zero as a fresh navigation command.
            core_.update_command({0, 0, 0, 0, 0, 0},
                                 *idle_received_at_ - command_timeout_);
            publish(core_.evaluate(*idle_received_at_), false, false);
          }
        }, options);
    timer_ = node_.create_wall_timer(
        kWatchdogPeriod, [this]() { watchdog(); }, callback_group_);
    RCLCPP_INFO(node_.get_logger(), "fake_vel_transform active");
  }

private:
  void command(const geometry_msgs::msg::Twist &input) {
    const auto now = std::chrono::steady_clock::now();
    if (idle_fresh(now)) {
      idle_override_active_ = true;
      core_.update_command({0, 0, 0, 0, 0, 0}, now);
    } else {
      core_.update_command({input.linear.x, input.linear.y, input.linear.z,
                            input.angular.x, input.angular.y, input.angular.z}, now);
    }
    schedule_deadline(command_deadline_, command_timeout_);
#ifdef FAKE_VEL_TRANSFORM_TEST_TIMING
    timing_observer->input_received({test::InputKind::command, now});
#endif
    publish(core_.evaluate(now), true, false);
  }

  void odometry(const nav_msgs::msg::Odometry &input) {
    const auto now = std::chrono::steady_clock::now();
    core_.update_odometry(input.header.frame_id, input.child_frame_id,
                          orientation(input.pose.pose.orientation), now);
    schedule_deadline(odometry_deadline_, reference_timeout_);
#ifdef FAKE_VEL_TRANSFORM_TEST_TIMING
    timing_observer->input_received({test::InputKind::odometry, now});
#endif
    publish(core_.evaluate(now), false, false);
  }

  void plan(const nav_msgs::msg::Path &input) {
    const auto now = std::chrono::steady_clock::now();
    const auto index =
        VelocityTransformCore::plan_reference_index(input.poses.size());
    const Quaternion selected =
        index ? orientation(input.poses[*index].pose.orientation)
              : Quaternion{0.0, 0.0, 0.0, 0.0};
    core_.update_plan_reference(input.header.frame_id, input.poses.size(),
                                selected, now);
    schedule_deadline(plan_deadline_, reference_timeout_);
#ifdef FAKE_VEL_TRANSFORM_TEST_TIMING
    timing_observer->input_received({test::InputKind::plan, now});
#endif
    publish(core_.evaluate(now), false, false);
  }

  void spin(const example_interfaces::msg::Float32 &input) {
    const auto now = std::chrono::steady_clock::now();
    core_.update_spin(static_cast<double>(input.data), now);
    publish(core_.evaluate(now), true, false);
  }

  bool idle_fresh(const std::chrono::steady_clock::time_point now) const {
    return guard_idle_ && idle_received_at_ &&
           now - *idle_received_at_ < std::chrono::milliseconds(250);
  }

  void watchdog() {
    const auto now = std::chrono::steady_clock::now();
    if (idle_fresh(now)) {
      // An explicit fresh guard-idle heartbeat permits only zero translation.
      idle_override_active_ = true;
      core_.update_command({0, 0, 0, 0, 0, 0}, now);
      publish(core_.evaluate(now), true, false);
      return;
    }
    if (idle_override_active_) {
      idle_override_active_ = false;
      core_.update_command({0, 0, 0, 0, 0, 0}, now - command_timeout_);
      publish(core_.evaluate(now), false, false);
    }
    backup_zero_due_ = !backup_zero_due_;
    publish(core_.evaluate(std::chrono::steady_clock::now()), false,
            backup_zero_due_);
  }

  void schedule_deadline(rclcpp::TimerBase::SharedPtr &deadline,
                         const std::chrono::milliseconds timeout) {
    // The timer fires `advance` before the deadline and evaluates the core as
    // of `now + advance`, so the published decision corresponds exactly to the
    // deadline while wall-clock jitter stays absorbed. Halving the timeout
    // keeps the period positive for every validated timeout (>= 1 ms).
    const auto advance = std::min(kDeadlineAdvance, timeout / 2);
    if (deadline) {
      deadline->cancel();
    }
    deadline = node_.create_wall_timer(
        timeout - advance,
        [this, &deadline, advance]() {
          deadline->cancel();
          const auto now = std::chrono::steady_clock::now();
          publish(core_.evaluate(now + advance), false, false);
        },
        callback_group_);
  }

  void emit(const TransformEvaluation &evaluation) {
#ifdef FAKE_VEL_TRANSFORM_TEST_TIMING
    timing_observer->publication_invoked({std::chrono::steady_clock::now(),
                                          evaluation.status,
                                          evaluation.output});
#endif
    publisher_->publish(message(evaluation.output));
  }

  void publish(const TransformEvaluation &evaluation, const bool command_event,
               const bool safety_tick) {
    const bool ready = evaluation.status == TransformStatus::ready;
    if (ready && command_event) {
      emit(evaluation);
      output_is_zero_ = false;
    } else if (!ready && (safety_tick || !output_is_zero_)) {
      emit(evaluation);
      output_is_zero_ = true;
    }
    if (!last_status_ || *last_status_ != evaluation.status) {
      if (ready) {
        RCLCPP_INFO(node_.get_logger(), "fake_vel_transform command ready");
      } else {
        RCLCPP_WARN(node_.get_logger(),
                    "fake_vel_transform command blocked status=%u",
                    static_cast<unsigned int>(evaluation.status));
      }
      last_status_ = evaluation.status;
    }
  }

  rclcpp::Node &node_;
  SingleInstanceLock ownership_;
  VelocityTransformCore core_;
  const std::chrono::milliseconds command_timeout_;
  const std::chrono::milliseconds reference_timeout_;
  rclcpp::Publisher<geometry_msgs::msg::Twist>::SharedPtr publisher_;
  rclcpp::CallbackGroup::SharedPtr callback_group_;
  rclcpp::Subscription<geometry_msgs::msg::Twist>::SharedPtr
      command_subscription_;
  rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr
      odometry_subscription_;
  rclcpp::Subscription<nav_msgs::msg::Path>::SharedPtr plan_subscription_;
  rclcpp::Subscription<example_interfaces::msg::Float32>::SharedPtr
      spin_subscription_;
  rclcpp::Subscription<example_interfaces::msg::Bool>::SharedPtr idle_subscription_;
  bool guard_idle_{false};
  bool idle_override_active_{false};
  std::optional<std::chrono::steady_clock::time_point> idle_received_at_;
  rclcpp::TimerBase::SharedPtr timer_;
  rclcpp::TimerBase::SharedPtr command_deadline_;
  rclcpp::TimerBase::SharedPtr odometry_deadline_;
  rclcpp::TimerBase::SharedPtr plan_deadline_;
  std::optional<TransformStatus> last_status_;
  bool backup_zero_due_{false};
  bool output_is_zero_{true};
};

FakeVelTransformNode::FakeVelTransformNode(const rclcpp::NodeOptions &options)
    : Node("fake_vel_transform", options) {
  initialize();
}

FakeVelTransformNode::~FakeVelTransformNode() = default;

void FakeVelTransformNode::initialize() {
  auto config = load_node_config(*this);
  auto ownership = SingleInstanceLock::acquire_production();
  if (std::holds_alternative<LockError>(ownership)) {
    throw std::runtime_error("fake_vel_transform ownership unavailable");
  }
  impl_ = std::make_unique<Impl>(
      *this, std::move(config),
      std::move(std::get<SingleInstanceLock>(ownership)));
}

} // namespace fake_vel_transform

#include <rclcpp_components/register_node_macro.hpp>
RCLCPP_COMPONENTS_REGISTER_NODE(fake_vel_transform::FakeVelTransformNode)
