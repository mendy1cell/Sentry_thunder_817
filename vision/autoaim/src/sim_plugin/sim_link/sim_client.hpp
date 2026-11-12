#pragma once

// rm_aim_sim 本机共享内存协议 v2 的 C++ 客户端（Linux，同机同用户）。
//
// 协议: https://github.com/ForgetWW520/rm_aim_sim  docs/protocol.md
// 实现改写自该仓库 examples/cpp/sim_client_demo.cpp（MIT License），改动:
//   * 线程安全: 状态轮询 / 指令发送 / 取图可以在不同线程并发调用；
//   * 指令里带 fire（示例固定 false）；
//   * 对外提供解析好的结构体，调用方不需要碰 JSON；
//   * 取图的大文件读取不持锁，不会卡住 100 Hz 的指令发送。
//
// 约定: 角度 rad，yaw 世界系左正，pitch 向下为正，与 ECSData / 下位机模型一致。

#include <cstdint>
#include <memory>
#include <optional>
#include <string>

#include <opencv2/core.hpp>

namespace sim_plugin::link
{

struct GimbalSample
{
    double yaw = 0.0;
    double pitch = 0.0; // 向下为正
    double yaw_vel = 0.0;
    double pitch_vel = 0.0;
};

struct WeaponSample
{
    double speed = 23.0;      // m/s
    double rate = 10.0;       // Hz
    double delay = 0.0;       // s
    double barrel_length = 0.0;
    double gravity = 9.8;
};

// 一次采样（state.json 或 frame.json 的元数据）。
struct Sample
{
    // 会话/车型/相机标定等任何一项变化都会让 generation 加一。
    // 消费方看到 generation 变化要丢弃旧图像、旧跟踪状态。
    std::uint64_t generation = 0;
    std::string session_id;
    double sim_time = 0.0;
    bool paused = false;
    bool control_enabled = false; // 仿真界面里"本机自瞄控制"开关
    GimbalSample gimbal;
    WeaponSample weapon;
    std::string target_team;  // 靶车阵营 "red" / "blue"（即敌方色）
    std::string target_robot; // 例如 "infantry_3"
    int image_width = 0;
    int image_height = 0;
};

struct Frame
{
    // RGB8（3 通道）、独立存储。与海康相机插件发布到 image_front 的通道顺序一致:
    // 框架约定 InputFrame.img 是 RGB，ThunderDetector 内部再做 RGB2BGR 喂网络。
    // 这里不要转成 BGR，否则检测器会再换一次通道，蓝灯条被当成红色。
    cv::Mat rgb;
    Sample sample; // 该帧采样时刻的状态（姿态/时间必须用这个，不能用最新 state）
};

class SimClient
{
public:
    // 通道目录不存在 / 属主不对 / 已被别的客户端锁住时抛 std::runtime_error。
    explicit SimClient(const std::string &channel);
    ~SimClient(); // 尽力发布一次 control=false

    SimClient(const SimClient &) = delete;
    SimClient &operator=(const SimClient &) = delete;

    // 读 state.json；有新的有效发布返回 true。
    bool pollState();

    // 最近一次状态；超过 200 ms 没有新发布（断流）时返回 nullopt。
    std::optional<Sample> freshState() const;

    // 发布指令。角度必须有限且 |x|<=1000，否则抛异常。
    // control 会被自动与"状态新鲜、未暂停、外部控制已开启"相与。
    // 尚未收到过任何状态时什么也不做。
    void send(bool control, bool fire, double yaw, double pitch);

    // 无未完成请求且状态新鲜时发新的取图请求。
    void requestFrame();

    // 取回已请求的帧；还没好返回 nullopt。请求超时 5 s 抛异常（多半是仿真跑在 --headless）。
    std::optional<Frame> tryFrame();

private:
    struct Impl;
    std::unique_ptr<Impl> impl_;
};

} // namespace sim_plugin::link
