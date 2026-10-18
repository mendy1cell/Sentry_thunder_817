// Copyright 2026 HERO Sentry maintainers
// Licensed under the Apache License, Version 2.0

#ifndef FAKE_VEL_TRANSFORM__TEST__STALE_TIMING_HARNESS_HPP_
#define FAKE_VEL_TRANSFORM__TEST__STALE_TIMING_HARNESS_HPP_

#include <algorithm>
#include <array>
#include <chrono>
#include <cmath>
#include <condition_variable>
#include <cstddef>
#include <memory>
#include <mutex>
#include <optional>
#include <thread>
#include <vector>

#include <geometry_msgs/msg/twist.hpp>
#include <nav_msgs/msg/odometry.hpp>
#include <nav_msgs/msg/path.hpp>
#include <rclcpp/rclcpp.hpp>

#include "fake_vel_transform/fake_vel_transform.hpp"
#include "timing_observer.hpp"

namespace fake_vel_transform::test {

using namespace std::chrono_literals;

struct OutputEvent {
  const SteadyTime received_at;
  const geometry_msgs::msg::Twist message;
};

inline bool exact_zero(const geometry_msgs::msg::Twist &message) {
  const std::array<double, 6> values{message.linear.x,  message.linear.y,
                                     message.linear.z,  message.angular.x,
                                     message.angular.y, message.angular.z};
  return std::all_of(values.begin(), values.end(), [](const double value) {
    return value == 0.0 && !std::signbit(value);
  });
}

inline bool exact_zero(const TwistOutput &output) {
  const std::array<double, 6> values{output.linear_x,  output.linear_y,
                                     output.linear_z,  output.angular_x,
                                     output.angular_y, output.angular_z};
  return std::all_of(values.begin(), values.end(), [](const double value) {
    return value == 0.0 && !std::signbit(value);
  });
}

class StaleTimingHarness final : public TimingObserver {
public:
  StaleTimingHarness() {
    set_timing_observer(this);
    node_ = std::make_shared<FakeVelTransformNode>(bench_options());
    source_ = std::make_shared<rclcpp::Node>("stale_timing_source");
    output_ = source_->create_subscription<geometry_msgs::msg::Twist>(
        "/control/chassis_cmd_vel", rclcpp::QoS(10).reliable(),
        [this](const geometry_msgs::msg::Twist &message) {
          std::lock_guard<std::mutex> lock(mutex_);
          outputs_.push_back({std::chrono::steady_clock::now(), message});
          changed_.notify_all();
        });
    command_ = source_->create_publisher<geometry_msgs::msg::Twist>(
        "/control/nav_cmd_vel", rclcpp::QoS(10).reliable());
    odometry_ = source_->create_publisher<nav_msgs::msg::Odometry>(
        "/localization/odometry", rclcpp::QoS(10).reliable());
    plan_ = source_->create_publisher<nav_msgs::msg::Path>(
        "/local_plan", rclcpp::QoS(10).reliable());
    executor_.add_node(source_);
    executor_.add_node(node_);
    executor_thread_ = std::thread([this]() { executor_.spin(); });
  }

  ~StaleTimingHarness() override {
    executor_.cancel();
    executor_thread_.join();
    set_timing_observer(nullptr);
  }

  StaleTimingHarness(const StaleTimingHarness &) = delete;
  StaleTimingHarness &operator=(const StaleTimingHarness &) = delete;

  bool wait_until_matched() {
    std::unique_lock<std::mutex> lock(mutex_);
    return changed_.wait_for(lock, 2s, [this]() {
      return output_->get_publisher_count() == 1U &&
             command_->get_subscription_count() == 1U &&
             odometry_->get_subscription_count() == 1U &&
             plan_->get_subscription_count() == 1U;
    });
  }

  std::optional<SteadyTime> send(const InputKind input) {
    const auto start = receipt_count();
    switch (input) {
    case InputKind::command:
      command_->publish(command_message());
      break;
    case InputKind::odometry:
      odometry_->publish(odometry_message());
      break;
    case InputKind::plan:
      plan_->publish(plan_message());
      break;
    }
    std::unique_lock<std::mutex> lock(mutex_);
    const auto received = [this, start, input]() {
      return std::find_if(
          receipts_.begin() + static_cast<std::ptrdiff_t>(start),
          receipts_.end(),
          [input](const InputReceipt &event) { return event.input == input; });
    };
    if (!changed_.wait_for(lock, 1s,
                           [&]() { return received() != receipts_.end(); })) {
      return std::nullopt;
    }
    return received()->received_at;
  }

  void wait_until(const SteadyTime deadline) {
    std::unique_lock<std::mutex> lock(mutex_);
    static_cast<void>(changed_.wait_until(lock, deadline, [deadline]() {
      return std::chrono::steady_clock::now() >= deadline;
    }));
  }

  std::size_t publication_count() const {
    std::lock_guard<std::mutex> lock(mutex_);
    return publications_.size();
  }

  std::size_t output_count() const {
    std::lock_guard<std::mutex> lock(mutex_);
    return outputs_.size();
  }

  std::optional<Publication>
  wait_for_publication(const std::size_t start, const TransformStatus status) {
    std::unique_lock<std::mutex> lock(mutex_);
    const auto matching = [this, start, status]() {
      return std::find_if(
          publications_.begin() + static_cast<std::ptrdiff_t>(start),
          publications_.end(), [status](const Publication &event) {
            return event.status == status;
          });
    };
    if (!changed_.wait_for(
            lock, 1s, [&]() { return matching() != publications_.end(); })) {
      return std::nullopt;
    }
    return *matching();
  }

  std::optional<OutputEvent> wait_for_zero(const std::size_t start,
                                           const SteadyTime published_at) {
    std::unique_lock<std::mutex> lock(mutex_);
    const auto matching = [this, start, published_at]() {
      return std::find_if(outputs_.begin() + static_cast<std::ptrdiff_t>(start),
                          outputs_.end(),
                          [published_at](const OutputEvent &event) {
                            return event.received_at >= published_at &&
                                   exact_zero(event.message);
                          });
    };
    if (!changed_.wait_for(lock, 1s,
                           [&]() { return matching() != outputs_.end(); })) {
      return std::nullopt;
    }
    return *matching();
  }

  void input_received(const InputReceipt &event) override {
    std::lock_guard<std::mutex> lock(mutex_);
    receipts_.push_back(event);
    changed_.notify_all();
  }

  void publication_invoked(const Publication &event) override {
    std::lock_guard<std::mutex> lock(mutex_);
    publications_.push_back(event);
    changed_.notify_all();
  }

private:
  static rclcpp::NodeOptions bench_options() {
    return rclcpp::NodeOptions().parameter_overrides(
        {rclcpp::Parameter("mode", "bench_loopback"),
         rclcpp::Parameter("map_frame", "map"),
         rclcpp::Parameter("base_frame", "base_link"),
         rclcpp::Parameter("max_linear", 1.0),
         rclcpp::Parameter("max_angular", 2.0),
         rclcpp::Parameter("command_timeout", 0.05),
         rclcpp::Parameter("reference_timeout", 0.08),
         rclcpp::Parameter("static_spin", 0.0),
         rclcpp::Parameter("forward_input_angular_z", true),
         rclcpp::Parameter("plan_heading_rotation", true),
         rclcpp::Parameter("use_sim_time", false)});
  }

  static geometry_msgs::msg::Twist command_message() {
    geometry_msgs::msg::Twist message;
    message.linear.x = 0.5;
    return message;
  }

  static geometry_msgs::msg::Quaternion yaw() {
    geometry_msgs::msg::Quaternion result;
    result.w = 1.0;
    return result;
  }

  static nav_msgs::msg::Odometry odometry_message() {
    nav_msgs::msg::Odometry message;
    message.header.frame_id = "map";
    message.child_frame_id = "base_link";
    message.pose.pose.orientation = yaw();
    return message;
  }

  static nav_msgs::msg::Path plan_message() {
    nav_msgs::msg::Path message;
    message.header.frame_id = "map";
    message.poses.resize(1U);
    message.poses.front().pose.orientation = yaw();
    return message;
  }

  std::size_t receipt_count() const {
    std::lock_guard<std::mutex> lock(mutex_);
    return receipts_.size();
  }

  mutable std::mutex mutex_;
  std::condition_variable changed_;
  std::vector<InputReceipt> receipts_;
  std::vector<Publication> publications_;
  std::vector<OutputEvent> outputs_;
  std::shared_ptr<FakeVelTransformNode> node_;
  std::shared_ptr<rclcpp::Node> source_;
  rclcpp::Subscription<geometry_msgs::msg::Twist>::SharedPtr output_;
  rclcpp::Publisher<geometry_msgs::msg::Twist>::SharedPtr command_;
  rclcpp::Publisher<nav_msgs::msg::Odometry>::SharedPtr odometry_;
  rclcpp::Publisher<nav_msgs::msg::Path>::SharedPtr plan_;
  rclcpp::executors::SingleThreadedExecutor executor_;
  std::thread executor_thread_;
};

} // namespace fake_vel_transform::test

#endif
