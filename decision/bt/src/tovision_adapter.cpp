#include <memory>

#include <rclcpp/rclcpp.hpp>
#include <rm_decision_interfaces/msg/robot_control.hpp>
#include <serial_interfaces/msg/tovision.hpp>

namespace {

template <typename T>
using MsgPtr = typename T::SharedPtr;

}  // namespace

// Routes the behavior tree's frozen /tovision target-selection message
// (HANDOFF.md section 6.4) onto the bridge-owned 0xA3 surface /robot_control.
//
// The frozen MCU protocol mapping (sentry_hardware_bridge/config/
// mcu_protocol.yaml hero_mapping) marks every Tovision field
// unsupported_by_source_protocol with behavior
// leave_unavailable_and_emit_diagnostic, so this adapter forwards only the
// provably-safe zero projection: chassis_spin_vel = 0, stop_gimbal_scan =
// false. A nonzero expect_spin_degree is NOT translated (degree vs rad/s
// semantics are unproven); it is dropped with a throttled diagnostic, which
// is exactly the recorded fail-closed behavior.
class TovisionAdapter : public rclcpp::Node {
   public:
    TovisionAdapter() : Node("tovision_adapter") {
        robot_control_pub_ =
            create_publisher<rm_decision_interfaces::msg::RobotControl>(
                "/robot_control", rclcpp::QoS(rclcpp::KeepLast(1)));
        tovision_sub_ =
            create_subscription<serial_interfaces::msg::Tovision>(
                "/tovision", rclcpp::QoS(rclcpp::KeepLast(1)),
                [this](MsgPtr<serial_interfaces::msg::Tovision> msg) {
                    publish(*msg);
                });
        RCLCPP_INFO(get_logger(),
                    "tovision adapter active (zero-safe 0xA3 routing)");
    }

   private:
    void publish(const serial_interfaces::msg::Tovision& request) {
        if (request.expect_spin_degree != 0.0F) {
            RCLCPP_WARN_THROTTLE(
                get_logger(), *get_clock(), 1000,
                "tovision expect_spin_degree=%.3f has no proven 0xA3 "
                "semantic (frozen hero_mapping: unsupported); emitting "
                "safe zero chassis_spin_vel",
                request.expect_spin_degree);
        }
        rm_decision_interfaces::msg::RobotControl message;
        message.stop_gimbal_scan = false;
        message.chassis_spin_vel = 0.0F;
        robot_control_pub_->publish(message);
    }

    rclcpp::Publisher<rm_decision_interfaces::msg::RobotControl>::SharedPtr
        robot_control_pub_;
    rclcpp::Subscription<serial_interfaces::msg::Tovision>::SharedPtr
        tovision_sub_;
};

int main(int argc, char** argv) {
    rclcpp::init(argc, argv);
    rclcpp::spin(std::make_shared<TovisionAdapter>());
    rclcpp::shutdown();
    return 0;
}
