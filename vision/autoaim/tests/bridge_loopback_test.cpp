// T12 DecisionBridge 回环测试（ctest -R bridge）：
//   1) 编码 → CRC16 校验 → 解码全等（type 1/2/3 三种帧，尺寸断言 37/50/87B）
//   2) 坏 magic / 坏 version / 坏 type / 坏长度（截断+超长）/ 坏 CRC →
//      classify 分类正确 + UDP 路径丢弃分类计数（bridge_protocol §3 校验顺序）
//   3) UDP 回环 RX：测试进程向 listen_port 发 ChassisCommand 帧 →
//      BridgeCore::recv_round（插件 process() 的同一条 RX 路径）解码 → 断言输出
//   4) UDP 回环 TX：注入 RefereeData / SelectedTarget → ROS 侧端口收到
//      二进制帧 + CRC 通过 + 解码全等
//   5) 出向限频（≤50Hz latest-wins 跳帧）
//   6) ROS 侧离线：send ECONNREFUSED 计数不崩，对端恢复后同一 socket 直通
//   7) recv_round 空闲阻塞受 SO_RCVTIMEO=50ms 约束（单次 process 阻塞上界）
//   8) config/plugins/DecisionBridge.json 解析校验（失败抛异常，declare fail-fast）
//
// 说明：对齐 receive_decoder_test 先例——插件纯逻辑头（bridge_core.hpp 是
// 插件 RX/TX 的同一实现，DecisionBridgePlugin 仅包日志与 Context 端点）经
// 相对路径引入，tests/CMakeLists.txt 不动（glob 自动注册）。
#include <gtest/gtest.h>

#include <arpa/inet.h>
#include <netinet/in.h>
#include <sys/socket.h>
#include <unistd.h>

#include <array>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <cstring>
#include <filesystem>
#include <fstream>
#include <thread>
#include <vector>

#include "protocol/crc.hpp"

#include "../src/app_plugin/decision_bridge/include/decision_bridge/bridge_core.hpp"
#include "../src/app_plugin/decision_bridge/include/decision_bridge/config.hpp"
#include "../src/app_plugin/include/bridge_protocol.hpp"

namespace
{

using bridge_protocol::DecodeStatus;
using decision_bridge::BridgeConfig;
using decision_bridge::BridgeCore;

// 回环测试样例（非平凡值：负数/大数/布尔真，避免全零假阳性）
ChassisCommand sample_chassis()
{
    ChassisCommand command;
    command.linear_x = -1.25;
    command.linear_y = 0.5;
    command.angular_z = 2.75;
    command.stop_gimbal_scan = true;
    command.chassis_spin_vel = -3.5f;
    return command;
}

RefereeData sample_referee()
{
    RefereeData referee;
    std::uint16_t hp = 100;
    for (auto *field : {&referee.red_1_robot_hp, &referee.red_2_robot_hp, &referee.red_3_robot_hp,
                        &referee.red_4_robot_hp, &referee.red_5_robot_hp, &referee.red_7_robot_hp,
                        &referee.red_outpost_hp, &referee.red_base_hp, &referee.blue_1_robot_hp,
                        &referee.blue_2_robot_hp, &referee.blue_3_robot_hp, &referee.blue_4_robot_hp,
                        &referee.blue_5_robot_hp, &referee.blue_7_robot_hp, &referee.blue_outpost_hp,
                        &referee.blue_base_hp})
    {
        *field = hp;
        hp += 7;
    }
    referee.game_progress = 4;
    referee.stage_remain_time = 275;
    referee.robot_id = 17;
    referee.current_hp = 400;
    referee.shooter_heat = 120;
    referee.team_color = true;
    referee.is_attacked = true;
    return referee;
}

bridge_protocol::SelectedTargetData sample_target()
{
    bridge_protocol::SelectedTargetData target{};
    target.enemy_color = 1;
    target.is_start = 1;
    target.is_ready = 1;
    target.yaw = -1.5;
    target.pitch = 0.25;
    target.roll = 3.14159;
    target.mode = 2;
    target.tracking = 1;
    target.id = 3;
    target.armors_num = 4;
    for (std::size_t i = 0; i < 12; ++i)
        target.state[i] = static_cast<float>(i) - 2.5f;
    return target;
}

// ---- socket 工具 -------------------------------------------------------------

// 探测一个空闲 UDP 端口（bind(0) → 读回 → 关闭）。回环测试端口用，冲突概率可忽略。
std::uint16_t free_udp_port()
{
    const int fd = ::socket(AF_INET, SOCK_DGRAM, 0);
    if (fd < 0)
        throw std::runtime_error("free_udp_port: socket() failed");
    sockaddr_in addr{};
    addr.sin_family = AF_INET;
    addr.sin_addr.s_addr = htonl(INADDR_LOOPBACK);
    addr.sin_port = 0;
    if (::bind(fd, reinterpret_cast<sockaddr *>(&addr), sizeof(addr)) < 0)
    {
        ::close(fd);
        throw std::runtime_error("free_udp_port: bind() failed");
    }
    socklen_t len = sizeof(addr);
    if (::getsockname(fd, reinterpret_cast<sockaddr *>(&addr), &len) < 0)
    {
        ::close(fd);
        throw std::runtime_error("free_udp_port: getsockname() failed");
    }
    const std::uint16_t port = ntohs(addr.sin_port);
    ::close(fd);
    return port;
}

class UdpReceiver
{
public:
    explicit UdpReceiver(std::uint16_t port)
    {
        fd_ = ::socket(AF_INET, SOCK_DGRAM, 0);
        if (fd_ < 0)
            throw std::runtime_error("UdpReceiver: socket() failed");
        timeval timeout{};
        timeout.tv_sec = 2;
        timeout.tv_usec = 0;
        ::setsockopt(fd_, SOL_SOCKET, SO_RCVTIMEO, &timeout, sizeof(timeout));
        sockaddr_in addr{};
        addr.sin_family = AF_INET;
        addr.sin_addr.s_addr = htonl(INADDR_LOOPBACK);
        addr.sin_port = htons(port);
        if (::bind(fd_, reinterpret_cast<sockaddr *>(&addr), sizeof(addr)) < 0)
        {
            ::close(fd_);
            throw std::runtime_error("UdpReceiver: bind() failed on port " + std::to_string(port));
        }
    }
    ~UdpReceiver()
    {
        if (fd_ >= 0)
            ::close(fd_);
    }
    UdpReceiver(const UdpReceiver &) = delete;
    UdpReceiver &operator=(const UdpReceiver &) = delete;

    // 阻塞收一个数据报（2s 超时），返回空 vector 表示超时未收到。
    std::vector<std::uint8_t> receive()
    {
        std::vector<std::uint8_t> buffer(4096);
        const ssize_t n = ::recvfrom(fd_, buffer.data(), buffer.size(), 0, nullptr, nullptr);
        if (n < 0)
            return {};
        buffer.resize(static_cast<std::size_t>(n));
        return buffer;
    }

private:
    int fd_ = -1;
};

// ROS 侧节点拓扑（T13 镜像，BRIDGE_SPEC §7）：单一 socket 绑定 ros_side_port，
// 向框架 listen_port 双向收发。框架侧 RX socket connect 到 ros_side_host:port
// 后，内核只接受该源的数据报——从其它源端口发来的帧会被静默过滤，这是规格
// 冻结的互联契约，本测试按真实拓扑构造发送端。
class RosSidePeer
{
public:
    RosSidePeer()
    {
        fd_ = ::socket(AF_INET, SOCK_DGRAM, 0);
        if (fd_ < 0)
            throw std::runtime_error("RosSidePeer: socket() failed");
        sockaddr_in addr{};
        addr.sin_family = AF_INET;
        addr.sin_addr.s_addr = htonl(INADDR_LOOPBACK);
        addr.sin_port = 0;
        if (::bind(fd_, reinterpret_cast<sockaddr *>(&addr), sizeof(addr)) < 0)
        {
            ::close(fd_);
            throw std::runtime_error("RosSidePeer: bind() failed");
        }
        socklen_t len = sizeof(addr);
        if (::getsockname(fd_, reinterpret_cast<sockaddr *>(&addr), &len) < 0)
        {
            ::close(fd_);
            throw std::runtime_error("RosSidePeer: getsockname() failed");
        }
        port_ = ntohs(addr.sin_port);
    }
    ~RosSidePeer()
    {
        if (fd_ >= 0)
            ::close(fd_);
    }
    RosSidePeer(const RosSidePeer &) = delete;
    RosSidePeer &operator=(const RosSidePeer &) = delete;

    [[nodiscard]] std::uint16_t port() const { return port_; }

    void send_to(std::uint16_t dest_port, const std::vector<std::uint8_t> &bytes) const
    {
        sockaddr_in addr{};
        addr.sin_family = AF_INET;
        addr.sin_addr.s_addr = htonl(INADDR_LOOPBACK);
        addr.sin_port = htons(dest_port);
        const ssize_t n = ::sendto(fd_, bytes.data(), bytes.size(), 0,
                                   reinterpret_cast<sockaddr *>(&addr), sizeof(addr));
        ASSERT_EQ(n, static_cast<ssize_t>(bytes.size()));
    }

private:
    int fd_ = -1;
    std::uint16_t port_ = 0;
};

BridgeConfig make_config(std::uint16_t listen_port, std::uint16_t ros_port, int min_tx_interval_ms)
{
    BridgeConfig config;
    config.listen_port = listen_port;
    config.ros_side_host = "127.0.0.1";
    config.ros_side_port = ros_port;
    config.min_tx_interval = std::chrono::milliseconds(min_tx_interval_ms);
    return config;
}

} // namespace

// ---------------------------------------------------------------------------
// 1) 编码 → CRC → 解码全等
// ---------------------------------------------------------------------------
TEST(BridgeLoopback, ChassisCommandCodecRoundtrip)
{
    const ChassisCommand original = sample_chassis();
    const auto frame = bridge_protocol::encode_chassis_frame(original);

    ASSERT_EQ(frame.size(), bridge_protocol::kChassisCommandFrameSize); // 37B
    EXPECT_EQ(std::memcmp(frame.data(), bridge_protocol::kMagic, 4), 0);
    EXPECT_EQ(frame[4], bridge_protocol::kVersion);
    EXPECT_EQ(frame[5], static_cast<std::uint8_t>(bridge_protocol::FrameType::ChassisCommand));
    EXPECT_TRUE(crc16::Verify_CRC16_Check_Sum(frame.data(), static_cast<std::uint32_t>(frame.size())));

    const auto decoded = bridge_protocol::decode_chassis_frame(frame.data(), frame.size());
    ASSERT_TRUE(decoded.has_value());
    EXPECT_DOUBLE_EQ(decoded->linear_x, original.linear_x);
    EXPECT_DOUBLE_EQ(decoded->linear_y, original.linear_y);
    EXPECT_DOUBLE_EQ(decoded->angular_z, original.angular_z);
    EXPECT_TRUE(decoded->stop_gimbal_scan);
    EXPECT_FLOAT_EQ(decoded->chassis_spin_vel, original.chassis_spin_vel);
}

TEST(BridgeLoopback, RefereeDataCodecRoundtrip)
{
    const RefereeData original = sample_referee();
    const auto frame = bridge_protocol::encode_referee_frame(original);

    ASSERT_EQ(frame.size(), bridge_protocol::kRefereeDataFrameSize); // 50B
    EXPECT_TRUE(crc16::Verify_CRC16_Check_Sum(frame.data(), static_cast<std::uint32_t>(frame.size())));

    const auto decoded = bridge_protocol::decode_referee_frame(frame.data(), frame.size());
    ASSERT_TRUE(decoded.has_value());
    EXPECT_EQ(decoded->red_1_robot_hp, original.red_1_robot_hp);
    EXPECT_EQ(decoded->red_base_hp, original.red_base_hp);
    EXPECT_EQ(decoded->blue_1_robot_hp, original.blue_1_robot_hp);
    EXPECT_EQ(decoded->blue_base_hp, original.blue_base_hp);
    EXPECT_EQ(decoded->blue_outpost_hp, original.blue_outpost_hp);
    EXPECT_EQ(decoded->game_progress, original.game_progress);
    EXPECT_EQ(decoded->stage_remain_time, original.stage_remain_time);
    EXPECT_EQ(decoded->robot_id, original.robot_id);
    EXPECT_EQ(decoded->current_hp, original.current_hp);
    EXPECT_EQ(decoded->shooter_heat, original.shooter_heat);
    EXPECT_TRUE(decoded->team_color);
    EXPECT_TRUE(decoded->is_attacked);
}

TEST(BridgeLoopback, SelectedTargetCodecRoundtrip)
{
    const auto original = sample_target();
    const auto frame = bridge_protocol::encode_selected_target_frame(original);

    ASSERT_EQ(frame.size(), bridge_protocol::kSelectedTargetFrameSize); // 87B
    EXPECT_TRUE(crc16::Verify_CRC16_Check_Sum(frame.data(), static_cast<std::uint32_t>(frame.size())));

    const auto decoded = bridge_protocol::decode_selected_target_frame(frame.data(), frame.size());
    ASSERT_TRUE(decoded.has_value());
    EXPECT_EQ(std::memcmp(&*decoded, &original, sizeof(original)), 0);
}

// ---------------------------------------------------------------------------
// 2) 坏帧分类（bridge_protocol §3 校验顺序）
// ---------------------------------------------------------------------------
TEST(BridgeLoopback, ClassifyRejectsBadFrames)
{
    const auto frame = bridge_protocol::encode_chassis_frame(sample_chassis());
    const auto *data = frame.data();
    const auto size = frame.size();

    EXPECT_EQ(bridge_protocol::classify_frame(data, size, bridge_protocol::FrameType::ChassisCommand),
              DecodeStatus::Ok);

    std::vector<std::uint8_t> bad;

    bad = frame;
    bad[0] = 'X';
    EXPECT_EQ(bridge_protocol::classify_frame(bad.data(), bad.size(), bridge_protocol::FrameType::ChassisCommand),
              DecodeStatus::BadMagic);

    bad = frame;
    bad[4] = 2;
    EXPECT_EQ(bridge_protocol::classify_frame(bad.data(), bad.size(), bridge_protocol::FrameType::ChassisCommand),
              DecodeStatus::BadVersion);

    bad = frame;
    bad[5] = 9;
    EXPECT_EQ(bridge_protocol::classify_frame(bad.data(), bad.size(), bridge_protocol::FrameType::ChassisCommand),
              DecodeStatus::BadType);

    // 框架→ROS 方向的 type 2 帧对 RX（只接受 type 1）同样是 BadType
    const auto referee_frame = bridge_protocol::encode_referee_frame(sample_referee());
    EXPECT_EQ(bridge_protocol::classify_frame(referee_frame.data(), referee_frame.size(),
                                              bridge_protocol::FrameType::ChassisCommand),
              DecodeStatus::BadType);

    EXPECT_EQ(bridge_protocol::classify_frame(data, size - 1, bridge_protocol::FrameType::ChassisCommand),
              DecodeStatus::BadLength);
    EXPECT_EQ(bridge_protocol::classify_frame(data, size + 1, bridge_protocol::FrameType::ChassisCommand),
              DecodeStatus::BadLength);
    EXPECT_EQ(bridge_protocol::classify_frame(data, 4, bridge_protocol::FrameType::ChassisCommand),
              DecodeStatus::BadLength);
    EXPECT_EQ(bridge_protocol::classify_frame(nullptr, size, bridge_protocol::FrameType::ChassisCommand),
              DecodeStatus::BadLength);

    bad = frame;
    bad.back() ^= 0xFF; // 破坏 CRC 低字节
    EXPECT_EQ(bridge_protocol::classify_frame(bad.data(), bad.size(), bridge_protocol::FrameType::ChassisCommand),
              DecodeStatus::BadCrc);

    bad = frame;
    bad[bridge_protocol::kHeaderSize + 3] ^= 0x01; // 破坏 payload → CRC 失配
    EXPECT_EQ(bridge_protocol::classify_frame(bad.data(), bad.size(), bridge_protocol::FrameType::ChassisCommand),
              DecodeStatus::BadCrc);
    EXPECT_FALSE(bridge_protocol::decode_chassis_frame(bad.data(), bad.size()).has_value());
}

// ---------------------------------------------------------------------------
// 3) UDP 回环 RX：listen_port 收 ChassisCommand 帧 + 坏包丢弃分类计数
// ---------------------------------------------------------------------------
TEST(BridgeLoopback, UdpReceivePushesDecodedChassisCommand)
{
    RosSidePeer ros_side; // 发送源端口 = 框架 connect 的对端端口（T13 拓扑）
    const std::uint16_t listen_port = free_udp_port();
    BridgeCore core(make_config(listen_port, ros_side.port(), 0));
    ASSERT_TRUE(core.ensure_socket());

    std::vector<ChassisCommand> received;
    const auto command = sample_chassis();
    ros_side.send_to(listen_port, bridge_protocol::encode_chassis_frame(command));

    core.recv_round([&](const ChassisCommand &cmd) { received.push_back(cmd); });

    ASSERT_EQ(received.size(), 1u);
    EXPECT_DOUBLE_EQ(received[0].linear_x, command.linear_x);
    EXPECT_DOUBLE_EQ(received[0].linear_y, command.linear_y);
    EXPECT_DOUBLE_EQ(received[0].angular_z, command.angular_z);
    EXPECT_TRUE(received[0].stop_gimbal_scan);
    EXPECT_FLOAT_EQ(received[0].chassis_spin_vel, command.chassis_spin_vel);
    EXPECT_EQ(core.stats().rx_chassis_ok, 1u);
    EXPECT_EQ(core.stats().rx_dropped_total(), 0u);
}

TEST(BridgeLoopback, UdpReceiveDropsBadDatagramsByClass)
{
    RosSidePeer ros_side;
    const std::uint16_t listen_port = free_udp_port();
    BridgeCore core(make_config(listen_port, ros_side.port(), 0));
    ASSERT_TRUE(core.ensure_socket());

    const auto good = bridge_protocol::encode_chassis_frame(sample_chassis());

    auto bad_magic = good;
    bad_magic[0] = 'X';
    auto bad_version = good;
    bad_version[4] = 9;
    auto bad_type = good;
    bad_type[5] = 7;
    auto bad_crc = good;
    bad_crc.back() ^= 0xFF;
    std::vector<std::uint8_t> truncated(good.begin(), good.end() - 1);
    // 超长数据报（>2048B 接收缓冲 → recvfrom 截断 → BadLength）
    std::vector<std::uint8_t> oversized(3000, 0);
    std::memcpy(oversized.data(), good.data(), good.size());
    // type 2 帧（框架→ROS 方向）发给 RX 端口 → BadType
    const auto wrong_direction = bridge_protocol::encode_referee_frame(sample_referee());

    ros_side.send_to(listen_port, bad_magic);
    ros_side.send_to(listen_port, bad_version);
    ros_side.send_to(listen_port, bad_type);
    ros_side.send_to(listen_port, bad_crc);
    ros_side.send_to(listen_port, truncated);
    ros_side.send_to(listen_port, oversized);
    ros_side.send_to(listen_port, wrong_direction);
    ros_side.send_to(listen_port, good); // 混入的唯一合法帧

    int pushed = 0;
    core.recv_round([&](const ChassisCommand &) { ++pushed; });

    EXPECT_EQ(pushed, 1); // 只有合法帧产出
    const auto &stats = core.stats();
    EXPECT_EQ(stats.rx_chassis_ok, 1u);
    EXPECT_EQ(stats.rx_dropped_bad_magic, 1u);
    EXPECT_EQ(stats.rx_dropped_bad_version, 1u);
    EXPECT_EQ(stats.rx_dropped_bad_type, 2u); // 未知 type 7 + 反向 type 2
    EXPECT_EQ(stats.rx_dropped_bad_length, 2u); // 截断 + 超长
    EXPECT_EQ(stats.rx_dropped_bad_crc, 1u);
    EXPECT_EQ(stats.rx_dropped_total(), 7u);
}

TEST(BridgeLoopback, UdpReceiveLatestWinsDrainsQueue)
{
    RosSidePeer ros_side;
    const std::uint16_t listen_port = free_udp_port();
    BridgeCore core(make_config(listen_port, ros_side.port(), 0));
    ASSERT_TRUE(core.ensure_socket());

    ChassisCommand first = sample_chassis();
    ChassisCommand second = sample_chassis();
    second.linear_x = 9.5;
    ros_side.send_to(listen_port, bridge_protocol::encode_chassis_frame(first));
    ros_side.send_to(listen_port, bridge_protocol::encode_chassis_frame(second));

    std::vector<ChassisCommand> received;
    core.recv_round([&](const ChassisCommand &cmd) { received.push_back(cmd); });

    // 单轮排空（MSG_DONTWAIT）：两条都送达插件层，LatestBuffer 单槽覆写语义
    // 由 kChassisCmd buffer（latest-wins）保证最终只剩 second。
    ASSERT_EQ(received.size(), 2u);
    EXPECT_DOUBLE_EQ(received[1].linear_x, 9.5);
    EXPECT_EQ(core.stats().rx_chassis_ok, 2u);
}

// ---------------------------------------------------------------------------
// 4) UDP 回环 TX：注入 RefereeData / SelectedTarget → ROS 侧端口收到帧
// ---------------------------------------------------------------------------
TEST(BridgeLoopback, UdpSendRefereeFrameReceivedOnRosSide)
{
    const std::uint16_t ros_port = free_udp_port();
    UdpReceiver ros_side(ros_port);
    BridgeCore core(make_config(free_udp_port(), ros_port, 0));
    ASSERT_TRUE(core.ensure_socket());

    const RefereeData original = sample_referee();
    ASSERT_TRUE(core.send_referee(original));

    const auto frame = ros_side.receive();
    ASSERT_EQ(frame.size(), bridge_protocol::kRefereeDataFrameSize);
    EXPECT_TRUE(crc16::Verify_CRC16_Check_Sum(frame.data(), static_cast<std::uint32_t>(frame.size())));
    EXPECT_EQ(bridge_protocol::classify_frame(frame.data(), frame.size(),
                                              bridge_protocol::FrameType::RefereeData),
              DecodeStatus::Ok);

    const auto decoded = bridge_protocol::decode_referee_frame(frame.data(), frame.size());
    ASSERT_TRUE(decoded.has_value());
    EXPECT_EQ(decoded->red_1_robot_hp, original.red_1_robot_hp);
    EXPECT_EQ(decoded->blue_base_hp, original.blue_base_hp);
    EXPECT_EQ(decoded->stage_remain_time, original.stage_remain_time);
    EXPECT_EQ(decoded->robot_id, original.robot_id);
    EXPECT_EQ(decoded->shooter_heat, original.shooter_heat);
    EXPECT_TRUE(decoded->team_color);
    EXPECT_EQ(core.stats().tx_referee_frames, 1u);
}

TEST(BridgeLoopback, UdpSendSelectedTargetFrameReceivedOnRosSide)
{
    const std::uint16_t ros_port = free_udp_port();
    UdpReceiver ros_side(ros_port);
    BridgeCore core(make_config(free_udp_port(), ros_port, 0));
    ASSERT_TRUE(core.ensure_socket());

    const auto original = sample_target();
    ASSERT_TRUE(core.send_selected_target(original));

    const auto frame = ros_side.receive();
    ASSERT_EQ(frame.size(), bridge_protocol::kSelectedTargetFrameSize);
    EXPECT_TRUE(crc16::Verify_CRC16_Check_Sum(frame.data(), static_cast<std::uint32_t>(frame.size())));

    const auto decoded = bridge_protocol::decode_selected_target_frame(frame.data(), frame.size());
    ASSERT_TRUE(decoded.has_value());
    EXPECT_EQ(std::memcmp(&*decoded, &original, sizeof(original)), 0);
    EXPECT_EQ(core.stats().tx_selected_target_frames, 1u);
}

// ---------------------------------------------------------------------------
// 5) 出向限频（每流独立 ≤50Hz，latest-wins 跳帧）
// ---------------------------------------------------------------------------
TEST(BridgeLoopback, TxDropsBelowMinIntervalAreSkipped)
{
    const std::uint16_t ros_port = free_udp_port();
    UdpReceiver ros_side(ros_port); // 端口开放：排除 ECONNREFUSED 干扰，只测限频
    BridgeCore core(make_config(free_udp_port(), ros_port, 200));    ASSERT_TRUE(core.ensure_socket());

    const RefereeData referee = sample_referee();
    EXPECT_TRUE(core.send_referee(referee));
    EXPECT_FALSE(core.send_referee(referee)); // 200ms 内同流跳帧（latest-wins）
    EXPECT_EQ(core.stats().tx_skipped_rate_limited, 1u);
    EXPECT_EQ(core.stats().tx_referee_frames, 1u);

    // 每流独立限频（规格 §5）：type 3 流计时器独立，首帧不受 referee 流影响。
    EXPECT_TRUE(core.send_selected_target(sample_target()));
    EXPECT_EQ(core.stats().tx_selected_target_frames, 1u);
    EXPECT_FALSE(core.send_selected_target(sample_target()));
    EXPECT_EQ(core.stats().tx_skipped_rate_limited, 2u);

    std::this_thread::sleep_for(std::chrono::milliseconds(230));
    EXPECT_TRUE(core.send_referee(referee)); // 窗口过后恢复
    EXPECT_TRUE(core.send_selected_target(sample_target()));
    EXPECT_EQ(core.stats().tx_referee_frames, 2u);
    EXPECT_EQ(core.stats().tx_selected_target_frames, 2u);
}

// ---------------------------------------------------------------------------
// 6) ROS 侧离线：ECONNREFUSED 计数、不崩、对端恢复后同一 socket 直通
// ---------------------------------------------------------------------------
TEST(BridgeLoopback, RosSideOfflineEconnrefusedDoesNotCrashAndRecovers)
{
    // 空闲端口：无监听者 → 发送触发 ICMP port unreachable → connected socket
    // 的后续 send（或 recvfrom）返回 ECONNREFUSED。
    const std::uint16_t closed_port = free_udp_port();
    BridgeCore core(make_config(free_udp_port(), closed_port, 0));
    ASSERT_TRUE(core.ensure_socket());

    // 第 1 个 send 通常成功（ICMP 异步返回），后续 send 上报 ECONNREFUSED。
    for (int attempt = 0; attempt < 10 && core.stats().tx_econnrefused == 0; ++attempt)
    {
        core.send_referee(sample_referee());
        std::this_thread::sleep_for(std::chrono::milliseconds(60));
    }
    EXPECT_GE(core.stats().tx_econnrefused, 1u); // 离线可观测
    EXPECT_LE(core.stats().tx_econnrefused, core.stats().tx_errors);

    // 排空接收侧可能排队的 ICMP 错误（connected UDP 的 recvfrom 也可能上报它），
    // 两种路径都必须不崩、不关 socket。
    core.recv_round([](const ChassisCommand &) {});
    EXPECT_TRUE(core.socket_ok()); // 绝不因 ECONNREFUSED 拆 socket（规格 §6）

    // 对端恢复：同一 socket 不重连直接恢复发送（UDP 无连接状态）
    UdpReceiver ros_side(closed_port);
    ASSERT_TRUE(core.send_referee(sample_referee()));
    const auto frame = ros_side.receive();
    ASSERT_EQ(frame.size(), bridge_protocol::kRefereeDataFrameSize);
    EXPECT_TRUE(crc16::Verify_CRC16_Check_Sum(frame.data(), static_cast<std::uint32_t>(frame.size())));
}

// ---------------------------------------------------------------------------
// 7) 空闲阻塞上界：recv_round 受 SO_RCVTIMEO=50ms 约束
// ---------------------------------------------------------------------------
TEST(BridgeLoopback, RecvRoundIdleBlockingIsBounded)
{
    BridgeCore core(make_config(free_udp_port(), free_udp_port(), 0));
    ASSERT_TRUE(core.ensure_socket());

    const auto begin = std::chrono::steady_clock::now();
    core.recv_round([](const ChassisCommand &) {});
    const auto elapsed = std::chrono::steady_clock::now() - begin;
    const auto ms = std::chrono::duration_cast<std::chrono::milliseconds>(elapsed).count();

    EXPECT_GE(ms, 30);  // 空闲时第一个 recvfrom 吃满 SO_RCVTIMEO
    EXPECT_LT(ms, 1000); // 且确实有界（远小于无超时的永久阻塞）
}

// ---------------------------------------------------------------------------
// 8) 配置解析校验（declare() fail-fast 语义）
// ---------------------------------------------------------------------------
TEST(BridgeLoopback, ConfigParseAndValidation)
{
    namespace fs = std::filesystem;
    const auto dir = fs::temp_directory_path() / "bridge_loopback_test";
    fs::create_directories(dir);

    const auto valid = dir / "valid.json";
    {
        std::ofstream out(valid, std::ios::trunc);
        out << R"({"listen_port": 11616, "ros_side_host": "127.0.0.1", "ros_side_port": 11617, "min_tx_interval_ms": 20})";
    }
    const auto config = decision_bridge::load_config(valid);
    EXPECT_EQ(config.listen_port, 11616);
    EXPECT_EQ(config.ros_side_host, "127.0.0.1");
    EXPECT_EQ(config.ros_side_port, 11617);
    EXPECT_EQ(config.min_tx_interval, std::chrono::milliseconds(20));

    const auto expect_throw_on = [&dir](const std::string &name, const std::string &content)
    {
        const auto path = dir / name;
        std::ofstream out(path, std::ios::trunc);
        out << content;
        EXPECT_THROW(decision_bridge::load_config(path), std::runtime_error) << name;
    };

    expect_throw_on("missing_field.json", R"({"ros_side_host": "127.0.0.1", "ros_side_port": 11617})");
    expect_throw_on("bad_json.json", R"({"listen_port": )");
    expect_throw_on("zero_port.json", R"({"listen_port": 0, "ros_side_host": "h", "ros_side_port": 11617})");
    expect_throw_on("huge_port.json", R"({"listen_port": 11616, "ros_side_host": "h", "ros_side_port": 70000})");
    expect_throw_on("empty_host.json", R"({"listen_port": 11616, "ros_side_host": "", "ros_side_port": 11617})");
    expect_throw_on("string_port.json", R"({"listen_port": "x", "ros_side_host": "h", "ros_side_port": 11617})");
    expect_throw_on("bad_interval.json", R"({"listen_port": 11616, "ros_side_host": "h", "ros_side_port": 11617, "min_tx_interval_ms": 2000})");

    const auto nonexistent = dir / "nonexistent.json";
    fs::remove(nonexistent);
    EXPECT_THROW(decision_bridge::load_config(nonexistent), std::runtime_error);

    // 仓库实际交付的配置必须能通过解析校验
    const fs::path repo_config = fs::path{__FILE__}.parent_path().parent_path() /
                                 "config" / "plugins" / "DecisionBridge.json";
    if (fs::exists(repo_config))
    {
        const auto shipped = decision_bridge::load_config(repo_config);
        EXPECT_GE(shipped.listen_port, 1);
        EXPECT_FALSE(shipped.ros_side_host.empty());
        EXPECT_GE(shipped.ros_side_port, 1);
    }
}
