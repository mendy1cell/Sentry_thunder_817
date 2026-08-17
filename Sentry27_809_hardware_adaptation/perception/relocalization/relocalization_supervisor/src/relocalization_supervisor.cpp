// Copyright 2026 HERO Sentry maintainers
// Licensed under the Apache License, Version 2.0

#include <chrono>
#include <optional>
#include <string>

#include <geometry_msgs/msg/transform_stamped.hpp>
#include <rclcpp/rclcpp.hpp>
#include <std_msgs/msg/bool.hpp>
#include <std_srvs/srv/empty.hpp>

#include "relocalization_supervisor/escalation.hpp"

namespace {

class RelocalizationSupervisor : public rclcpp::Node {
public:
  RelocalizationSupervisor()
      : Node("relocalization_supervisor"), policy_(0, 0.0),
        service_limiter_(0.0) {
    max_rejects_ = this->declare_parameter<int>("max_rejects", 5);
    seed_topic_ =
        this->declare_parameter<std::string>("seed_topic", "/localization/map_to_odom_seed");
    status_topic_ =
        this->declare_parameter<std::string>("status_topic", "/localization/reloc_status");
    result_topic_ =
        this->declare_parameter<std::string>("result_topic", "/shinji/result");
    result_timeout_s_ = this->declare_parameter<double>("result_timeout_s", 5.0);
    cooldown_s_ = this->declare_parameter<double>("escalation_cooldown_s", 10.0);
    if (max_rejects_ <= 0 || result_timeout_s_ <= 0.0 || cooldown_s_ < 0.0) {
      throw std::runtime_error("relocalization_supervisor: invalid escalation policy");
    }
    policy_ = relocalization_supervisor::EscalationPolicy(max_rejects_, cooldown_s_);
    service_limiter_ = relocalization_supervisor::ServiceTriggerLimiter(cooldown_s_);
    status_sub_ = this->create_subscription<std_msgs::msg::Bool>(
        status_topic_, 10,
        [this](const std_msgs::msg::Bool::SharedPtr message) {
          this->on_status(message->data);
        });
    result_sub_ = this->create_subscription<geometry_msgs::msg::TransformStamped>(
        result_topic_, rclcpp::QoS(5).reliable(),
        [this](const geometry_msgs::msg::TransformStamped::SharedPtr message) {
          this->latest_result_ = *message;
          this->result_at_ = this->now();
        });
    seed_pub_ = this->create_publisher<geometry_msgs::msg::TransformStamped>(
        seed_topic_, 10);
    query_callback_group_ = this->create_callback_group(
        rclcpp::CallbackGroupType::MutuallyExclusive);
    query_client_ = this->create_client<std_srvs::srv::Empty>(
        "/localization/relocalize", rclcpp::ServicesQoS(),
        query_callback_group_);
  }

private:
  void on_status(bool accepted) {
    const bool fresh =
        latest_result_.has_value() &&
        (this->now() - result_at_) <=
            rclcpp::Duration::from_seconds(result_timeout_s_);
    const double now_s = this->now().seconds();
    switch (policy_.on_status(accepted, fresh, now_s)) {
    case relocalization_supervisor::EscalationAction::none:
      return;
    case relocalization_supervisor::EscalationAction::blocked_no_fresh_result:
      RCLCPP_WARN_THROTTLE(this->get_logger(), *this->get_clock(), 5000,
                           "escalation blocked: no fresh global result");
      if (!query_client_->service_is_ready()) {
        RCLCPP_WARN_THROTTLE(this->get_logger(), *this->get_clock(), 5000,
                             "global localization service is unavailable");
        return;
      }
      if (service_limiter_.should_trigger(now_s)) {
        query_client_->async_send_request(
            std::make_shared<std_srvs::srv::Empty::Request>());
        RCLCPP_INFO(this->get_logger(),
                    "requested global localization after seed-gated rejection");
      }
      return;
    case relocalization_supervisor::EscalationAction::publish_seed:
      RCLCPP_WARN(this->get_logger(),
                  "escalating after %d consecutive rejections", max_rejects_);
      seed_pub_->publish(*latest_result_);
      return;
    }
  }

  int max_rejects_;
  std::string seed_topic_;
  std::string status_topic_;
  std::string result_topic_;
  double result_timeout_s_;
  double cooldown_s_;
  std::optional<geometry_msgs::msg::TransformStamped> latest_result_;
  relocalization_supervisor::EscalationPolicy policy_;
  relocalization_supervisor::ServiceTriggerLimiter service_limiter_;
  rclcpp::Time result_at_;
  rclcpp::Subscription<std_msgs::msg::Bool>::SharedPtr status_sub_;
  rclcpp::Subscription<geometry_msgs::msg::TransformStamped>::SharedPtr result_sub_;
  rclcpp::Publisher<geometry_msgs::msg::TransformStamped>::SharedPtr seed_pub_;
  rclcpp::CallbackGroup::SharedPtr query_callback_group_;
  rclcpp::Client<std_srvs::srv::Empty>::SharedPtr query_client_;
};

} // namespace

int main(int argc, char **argv) {
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<RelocalizationSupervisor>());
  rclcpp::shutdown();
  return 0;
}
