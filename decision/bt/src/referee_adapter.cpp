#include <memory>

#include <rclcpp/rclcpp.hpp>
#include <rm_decision_interfaces/msg/all_robot_hp.hpp>
#include <rm_decision_interfaces/msg/game_status.hpp>
#include <rm_decision_interfaces/msg/robot_status.hpp>
#include <serial_interfaces/msg/refree.hpp>

namespace {

template <typename T>
using MsgPtr = typename T::SharedPtr;

}  // namespace

class RefereeAdapter : public rclcpp::Node {
   public:
    RefereeAdapter() : Node("referee_adapter") {
        competition_type_ = declare_parameter<int>("competition_type", 0);
        rune_available_ = declare_parameter<int>("rune_available", 0);
        dart_target_ = declare_parameter<int>("dart_target", 0);
        max_hp_ = declare_parameter<int>("max_hp", 0);

        refree_pub_ =
            create_publisher<serial_interfaces::msg::Refree>("refree_msg", 10);
        all_robot_hp_sub_ =
            create_subscription<rm_decision_interfaces::msg::AllRobotHP>(
                "/all_robot_hp", 3,
                [this](MsgPtr<rm_decision_interfaces::msg::AllRobotHP> msg) {
                    all_robot_hp_ = *msg;
                    has_all_robot_hp_ = true;
                    publish();
                });
        robot_status_sub_ =
            create_subscription<rm_decision_interfaces::msg::RobotStatus>(
                "/robot_status", 10,
                [this](MsgPtr<rm_decision_interfaces::msg::RobotStatus> msg) {
                    robot_status_ = *msg;
                    has_robot_status_ = true;
                    publish();
                });
        game_status_sub_ =
            create_subscription<rm_decision_interfaces::msg::GameStatus>(
                "/game_status", 1,
                [this](MsgPtr<rm_decision_interfaces::msg::GameStatus> msg) {
                    game_status_ = *msg;
                    has_game_status_ = true;
                    publish();
                });
        RCLCPP_INFO(get_logger(), "referee adapter active");
    }

   private:
    void publish() {
        serial_interfaces::msg::Refree message;

        // Static per-match values the referee packets do not carry.
        message.competition_type = static_cast<uint8_t>(competition_type_);
        message.dart_target = static_cast<uint8_t>(dart_target_);
        message.energy_mechanism_available =
            static_cast<uint8_t>(rune_available_);
        message.max_hp = static_cast<uint16_t>(max_hp_);

        if (has_game_status_) {
            message.competition_stage = game_status_.game_progress;
            message.stage_time = game_status_.stage_remain_time;
        }
        if (has_robot_status_) {
            message.robot_id = robot_status_.robot_id;
            message.current_hp = robot_status_.current_hp;
            team_is_blue_ = robot_status_.team_color;
        }
        if (has_all_robot_hp_) {
            const auto& hp = all_robot_hp_;
            if (team_is_blue_) {
                message.friend_hero = hp.blue_1_robot_hp;
                message.friend_engineer = hp.blue_2_robot_hp;
                message.friend_infantry3 = hp.blue_3_robot_hp;
                message.friend_infantry4 = hp.blue_4_robot_hp;
                message.friend_sentry = hp.blue_7_robot_hp;
                message.friend_outpost = hp.blue_outpost_hp;
                message.friend_base = hp.blue_base_hp;
                message.enemy_outpost_hp = hp.red_outpost_hp;
                message.enemy_base_hp = hp.red_base_hp;
            } else {
                message.friend_hero = hp.red_1_robot_hp;
                message.friend_engineer = hp.red_2_robot_hp;
                message.friend_infantry3 = hp.red_3_robot_hp;
                message.friend_infantry4 = hp.red_4_robot_hp;
                message.friend_sentry = hp.red_7_robot_hp;
                message.friend_outpost = hp.red_outpost_hp;
                message.friend_base = hp.red_base_hp;
                message.enemy_outpost_hp = hp.blue_outpost_hp;
                message.enemy_base_hp = hp.blue_base_hp;
            }
        }

        refree_pub_->publish(message);
    }

    rclcpp::Publisher<serial_interfaces::msg::Refree>::SharedPtr refree_pub_;
    rclcpp::Subscription<rm_decision_interfaces::msg::AllRobotHP>::SharedPtr
        all_robot_hp_sub_;
    rclcpp::Subscription<rm_decision_interfaces::msg::RobotStatus>::SharedPtr
        robot_status_sub_;
    rclcpp::Subscription<rm_decision_interfaces::msg::GameStatus>::SharedPtr
        game_status_sub_;

    rm_decision_interfaces::msg::AllRobotHP all_robot_hp_{};
    rm_decision_interfaces::msg::RobotStatus robot_status_{};
    rm_decision_interfaces::msg::GameStatus game_status_{};
    bool has_all_robot_hp_{false};
    bool has_robot_status_{false};
    bool has_game_status_{false};
    bool team_is_blue_{false};

    int competition_type_;
    int rune_available_;
    int dart_target_;
    int max_hp_;
};

int main(int argc, char** argv) {
    rclcpp::init(argc, argv);
    rclcpp::spin(std::make_shared<RefereeAdapter>());
    rclcpp::shutdown();
    return 0;
}
