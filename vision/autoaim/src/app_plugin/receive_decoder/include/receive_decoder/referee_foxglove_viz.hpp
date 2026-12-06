#pragma once

// 裁判系统 Foxglove 可视化辅助（供 ShmReceiveDecoder / RmReceiveDecoder 共用）。
//
// 话题（受 config/visualize.json modules.referee.* 热重载门控）：
//   /referee_status  modules.referee.status  比赛阶段/剩余时间/本机ID/血量/热量/己方色/敌方色/链路状态
//   /referee_hp      modules.referee.hp      红蓝双边 16 单位血量
//
// 无数据容错（核心要求）：
//   未收到裁判系统数据、bridge 未连接、串口未打开或 switches.json 关闭 referee 时，
//   不抛异常、不打 WARN/ERROR，照常以 ~5 Hz 发布默认零值与 available=false、age_s=-1，
//   Foxglove 面板始终可见且明确标示当前未收到裁判数据。

#include <chrono>
#include <cstdint>
#include <optional>

#include "foxglove_viz/foxglove_viz.hpp"
#include "foxglove_viz/viz_config.hpp"
#include "type/ECSData.hpp"
#include "type/RefereeData.hpp"

namespace receive_decoder
{

class RefereeFoxgloveViz
{
public:
    void onReferee(const RefereeData &data, std::chrono::steady_clock::time_point now) noexcept
    {
        last_referee_ = data;
        has_referee_ = true;
        last_referee_rx_ = now;
    }

    void onEnemyColor(MyColor enemy_color) noexcept
    {
        enemy_color_ = (enemy_color == MyColor::Blue) ? 1 : 0;
    }

    void resetSession() noexcept
    {
        has_referee_ = false;
        last_referee_ = RefereeData{};
        last_referee_rx_ = {};
        enemy_color_.reset();
    }

    void tick(std::chrono::steady_clock::time_point now, bool link_live) noexcept
    {
        if (last_pub_ != std::chrono::steady_clock::time_point{} &&
            now - last_pub_ < std::chrono::milliseconds(200))
        {
            return;
        }
        last_pub_ = now;

        try
        {
            if (!status_pub_ && foxglove_viz::viz::topic_enabled("referee", "status"))
            {
                status_pub_ = foxglove_viz::global_foxglove_server()
                    .create_publisher<bool, bool, double,
                                      int64_t, int64_t, int64_t,
                                      int64_t, int64_t, int64_t,
                                      bool, int64_t>(
                        "/referee_status",
                        {"available", "link_live", "age_s",
                         "game_progress", "stage_remain_time", "robot_id",
                         "current_hp", "shooter_heat", "team_color",
                         "is_attacked", "enemy_color"});
            }
            if (!hp_pub_ && foxglove_viz::viz::topic_enabled("referee", "hp"))
            {
                hp_pub_ = foxglove_viz::global_foxglove_server()
                    .create_publisher<bool,
                                      int64_t, int64_t, int64_t, int64_t,
                                      int64_t, int64_t, int64_t, int64_t,
                                      int64_t, int64_t, int64_t, int64_t,
                                      int64_t, int64_t, int64_t, int64_t>(
                        "/referee_hp",
                        {"available",
                         "red_1", "red_2", "red_3", "red_4",
                         "red_5", "red_7", "red_outpost", "red_base",
                         "blue_1", "blue_2", "blue_3", "blue_4",
                         "blue_5", "blue_7", "blue_outpost", "blue_base"});
            }

            const bool available = has_referee_ && link_live;
            const double age_s = available
                ? std::chrono::duration<double>(now - last_referee_rx_).count()
                : -1.0;
            const RefereeData r = available ? last_referee_ : RefereeData{};
            const int64_t team_color = available ? (r.team_color ? 1 : 0) : -1;
            const int64_t enemy_color = enemy_color_.value_or(-1);

            if (status_pub_)
            {
                status_pub_->publish(
                    available,
                    link_live,
                    age_s,
                    static_cast<int64_t>(r.game_progress),
                    static_cast<int64_t>(r.stage_remain_time),
                    static_cast<int64_t>(r.robot_id),
                    static_cast<int64_t>(r.current_hp),
                    static_cast<int64_t>(r.shooter_heat),
                    team_color,
                    r.is_attacked,
                    enemy_color);
            }

            if (hp_pub_)
            {
                hp_pub_->publish(
                    available,
                    static_cast<int64_t>(r.red_1_robot_hp),
                    static_cast<int64_t>(r.red_2_robot_hp),
                    static_cast<int64_t>(r.red_3_robot_hp),
                    static_cast<int64_t>(r.red_4_robot_hp),
                    static_cast<int64_t>(r.red_5_robot_hp),
                    static_cast<int64_t>(r.red_7_robot_hp),
                    static_cast<int64_t>(r.red_outpost_hp),
                    static_cast<int64_t>(r.red_base_hp),
                    static_cast<int64_t>(r.blue_1_robot_hp),
                    static_cast<int64_t>(r.blue_2_robot_hp),
                    static_cast<int64_t>(r.blue_3_robot_hp),
                    static_cast<int64_t>(r.blue_4_robot_hp),
                    static_cast<int64_t>(r.blue_5_robot_hp),
                    static_cast<int64_t>(r.blue_7_robot_hp),
                    static_cast<int64_t>(r.blue_outpost_hp),
                    static_cast<int64_t>(r.blue_base_hp));
            }
        }
        catch (...)
        {
            // 可视化是调试设施：任何异常静默吞掉，绝不干扰接收解码主循环。
        }
    }

private:
    bool has_referee_ = false;
    RefereeData last_referee_{};
    std::chrono::steady_clock::time_point last_referee_rx_{};
    std::optional<int64_t> enemy_color_;
    std::chrono::steady_clock::time_point last_pub_{};

    foxglove_viz::DataPublisher<
        bool, bool, double,
        int64_t, int64_t, int64_t,
        int64_t, int64_t, int64_t,
        bool, int64_t>::Ptr status_pub_;
    foxglove_viz::DataPublisher<
        bool,
        int64_t, int64_t, int64_t, int64_t,
        int64_t, int64_t, int64_t, int64_t,
        int64_t, int64_t, int64_t, int64_t,
        int64_t, int64_t, int64_t, int64_t>::Ptr hp_pub_;
};

} // namespace receive_decoder
