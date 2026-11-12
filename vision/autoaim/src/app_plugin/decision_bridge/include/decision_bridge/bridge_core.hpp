#pragma once
// =============================================================================
// bridge_core.hpp —— DecisionBridge 的 UDP 收发核心（T12）
//
// 无 glog / 无 ROS 依赖（测试 tests/bridge_loopback_test.cpp 直接复用）；
// 插件层（DecisionBridgePlugin.cpp）负责日志限频与错误契约包装。
//
// 契约（docs/BRIDGE_SPEC.md §6）：
//   - recv_round(): 本轮第一个 recvfrom 受 SO_RCVTIMEO=50ms 约束（阻塞上界），
//     后续排空用 MSG_DONTWAIT，每轮至多 64 个数据报 —— 单次调用阻塞 ≤50ms。
//   - TX 用 connect() 过的 UDP socket：ROS 侧离线时 send() 返回 ECONNREFUSED
//     （计数，不崩溃、不重连阻塞；UDP 无连接状态，对端恢复即通）。
//   - 出向每流独立限频 ≤50Hz（min_tx_interval，0 = 不限）。
//   - 坏包丢弃并分类计数（bridge_protocol::DecodeStatus）。
// =============================================================================

#include <array>
#include <cerrno>
#include <chrono>
#include <cstddef>
#include <cstdint>
#include <cstring>
#include <functional>
#include <netdb.h>
#include <netinet/in.h>
#include <string>
#include <sys/socket.h>
#include <unistd.h>

#include "../../../include/bridge_protocol.hpp"
// ^ 相对包含（先于 -I 路径解析）：tests 直接以相对路径引入本头时无
//   src/app_plugin/include 的 -I，必须能自解析（对齐 tests 引 mapping.hpp 先例）。

namespace decision_bridge
{

struct BridgeConfig
{
    std::uint16_t listen_port = 11616;         // 框架侧 UDP 绑定端口
    std::string ros_side_host = "127.0.0.1";   // ROS 桥（T13）地址
    std::uint16_t ros_side_port = 11617;       // ROS 桥 UDP 端口
    std::chrono::milliseconds min_tx_interval{20}; // 出向限频（≤50Hz），0 = 不限
};

struct BridgeStats
{
    // RX
    std::uint64_t rx_chassis_ok = 0;           // 合法 type 1 帧并 push
    std::uint64_t rx_dropped_bad_length = 0;
    std::uint64_t rx_dropped_bad_magic = 0;
    std::uint64_t rx_dropped_bad_version = 0;
    std::uint64_t rx_dropped_bad_type = 0;
    std::uint64_t rx_dropped_bad_crc = 0;
    // TX
    std::uint64_t tx_referee_frames = 0;
    std::uint64_t tx_selected_target_frames = 0;
    std::uint64_t tx_skipped_rate_limited = 0;
    std::uint64_t tx_errors = 0;               // 含 ECONNREFUSED
    std::uint64_t tx_econnrefused = 0;         // ROS 侧离线（子集计数）
    // socket
    std::uint64_t socket_open_failures = 0;

    std::uint64_t rx_dropped_total() const
    {
        return rx_dropped_bad_length + rx_dropped_bad_magic + rx_dropped_bad_version +
               rx_dropped_bad_type + rx_dropped_bad_crc;
    }
};

class BridgeCore
{
public:
    static constexpr std::size_t kMaxDatagramBytes = 2048; // 超长数据报 recvfrom 截断 → BadLength
    static constexpr int kMaxDatagramsPerRound = 64;       // 单轮处理上限（阻塞预算保护）
    static constexpr std::chrono::milliseconds kRecvTimeout{50}; // SO_RCVTIMEO（G13 阻塞契约）

    explicit BridgeCore(BridgeConfig config)
        : config_(std::move(config))
    {
    }

    ~BridgeCore()
    {
        close_socket();
    }

    BridgeCore(const BridgeCore &) = delete;
    BridgeCore &operator=(const BridgeCore &) = delete;

    // 幂等：成功后重复调用无害；失败关闭 fd 供下轮重试（非阻塞状态机）。
    bool ensure_socket()
    {
        if (fd_ >= 0)
            return true;

        fd_ = ::socket(AF_INET, SOCK_DGRAM, 0);
        if (fd_ < 0)
            return fail_open("socket() failed");

        timeval timeout{};
        timeout.tv_sec = 0;
        timeout.tv_usec = static_cast<long>(kRecvTimeout.count() * 1000); // ms → µs
        if (::setsockopt(fd_, SOL_SOCKET, SO_RCVTIMEO, &timeout, sizeof(timeout)) < 0)
            return fail_open("setsockopt(SO_RCVTIMEO) failed");

        sockaddr_in listen_addr{};
        listen_addr.sin_family = AF_INET;
        listen_addr.sin_addr.s_addr = htonl(INADDR_ANY);
        listen_addr.sin_port = htons(config_.listen_port);
        if (::bind(fd_, reinterpret_cast<sockaddr *>(&listen_addr), sizeof(listen_addr)) < 0)
            return fail_open("bind() failed on listen_port " + std::to_string(config_.listen_port));

        // TX 端 connect：内核绑定唯一对端 → ECONNREFUSED 可达（ROS 离线可观测）
        addrinfo hints{};
        hints.ai_family = AF_INET;
        hints.ai_socktype = SOCK_DGRAM;
        addrinfo *resolved = nullptr;
        const int gai = ::getaddrinfo(config_.ros_side_host.c_str(), std::to_string(config_.ros_side_port).c_str(),
                                      &hints, &resolved);
        if (gai != 0)
            return fail_open("getaddrinfo('" + config_.ros_side_host + "') failed: " + gai_strerror(gai));
        if (::connect(fd_, resolved->ai_addr, resolved->ai_addrlen) < 0)
        {
            ::freeaddrinfo(resolved);
            return fail_open("connect(" + config_.ros_side_host + ":" +
                             std::to_string(config_.ros_side_port) + ") failed");
        }
        ::freeaddrinfo(resolved);
        return true;
    }

    bool socket_ok() const { return fd_ >= 0; }

    void close_socket()
    {
        if (fd_ >= 0)
        {
            ::close(fd_);
            fd_ = -1;
        }
    }

    // RX 一轮（阻塞 ≤50ms）：合法 type 1 帧 → push_chassis(cmd)；
    // 坏包丢弃分类计数。硬 IO 错误 → 关 fd（下轮 ensure_socket() 重试）。
    void recv_round(const std::function<void(const ChassisCommand &)> &push_chassis)
    {
        if (fd_ < 0 || push_chassis == nullptr)
            return;

        std::array<std::uint8_t, kMaxDatagramBytes> datagram{};
        bool first = true; // 第一个 recvfrom 吃 SO_RCVTIMEO（≤50ms），其余非阻塞排空
        for (int i = 0; i < kMaxDatagramsPerRound; ++i)
        {
            const int flags = first ? 0 : MSG_DONTWAIT;
            first = false;
            const ssize_t n = ::recvfrom(fd_, datagram.data(), datagram.size(), flags, nullptr, nullptr);
            if (n < 0)
            {
                if (errno == EAGAIN || errno == EWOULDBLOCK || errno == EINTR)
                    break; // 排空 / 无数据 / 被信号打断：本轮结束
                if (errno == ECONNREFUSED)
                {
                    // connected UDP socket：先前 TX 触发的 ICMP port unreachable 可能
                    // 排队到下一次 recvfrom 才上报（而不是当次 send）。这不是 RX 通道
                    // 故障——记入离线计数（驱动插件层 1Hz WARN）并结束本轮，绝不
                    // 关 socket（UDP 无连接状态，ROS 侧恢复即通，规格 §6）。
                    ++stats_.tx_econnrefused;
                    ++stats_.tx_errors;
                    last_error_ = "recvfrom() reported ECONNREFUSED (ROS side offline)";
                    break;
                }
                last_error_ = std::string("recvfrom() failed: ") + std::strerror(errno);
                close_socket(); // 硬错误：交给下轮 ensure_socket() 重试状态机
                break;
            }
            handle_datagram(datagram.data(), static_cast<std::size_t>(n), push_chassis);
        }
    }

    // TX（每流独立限频，规格 §5）：有新值才由插件层调用。
    bool send_referee(const RefereeData &referee)
    {
        if (!tx_allowed(last_referee_tx_))
        {
            ++stats_.tx_skipped_rate_limited;
            return false;
        }
        last_referee_tx_ = std::chrono::steady_clock::now();
        if (!send_frame(bridge_protocol::encode_referee_frame(referee)))
            return false;
        ++stats_.tx_referee_frames;
        return true;
    }

    bool send_selected_target(const bridge_protocol::SelectedTargetData &target)
    {
        if (!tx_allowed(last_target_tx_))
        {
            ++stats_.tx_skipped_rate_limited;
            return false;
        }
        last_target_tx_ = std::chrono::steady_clock::now();
        if (!send_frame(bridge_protocol::encode_selected_target_frame(target)))
            return false;
        ++stats_.tx_selected_target_frames;
        return true;
    }

    const BridgeStats &stats() const { return stats_; }
    const std::string &last_error() const { return last_error_; }

private:
    bool fail_open(std::string message)
    {
        close_socket();
        ++stats_.socket_open_failures;
        last_error_ = std::move(message);
        return false;
    }

    bool tx_allowed(std::chrono::steady_clock::time_point &last_tx) const
    {
        if (config_.min_tx_interval.count() <= 0)
            return true;
        if (std::chrono::steady_clock::now() - last_tx < config_.min_tx_interval)
        {
            // latest-wins 跳帧：不排队，下一帧覆盖（规格 §5）
            return false;
        }
        return true;
    }

    void handle_datagram(const std::uint8_t *data, std::size_t size,
                         const std::function<void(const ChassisCommand &)> &push_chassis)
    {
        // RX 方向只接受 type 1（指令）；分类计数对齐规格 §3 校验顺序
        switch (bridge_protocol::classify_frame(data, size, bridge_protocol::FrameType::ChassisCommand))
        {
            case bridge_protocol::DecodeStatus::Ok:
            {
                auto command = bridge_protocol::decode_chassis_frame(data, size);
                if (command.has_value())
                {
                    push_chassis(*command); // kChassisCmd 单槽覆写：latest-wins
                    ++stats_.rx_chassis_ok;
                }
                else
                {
                    ++stats_.rx_dropped_bad_crc; // classify 与 decode 不可能分歧，防御性兜底
                }
                break;
            }
            case bridge_protocol::DecodeStatus::BadLength: ++stats_.rx_dropped_bad_length; break;
            case bridge_protocol::DecodeStatus::BadMagic: ++stats_.rx_dropped_bad_magic; break;
            case bridge_protocol::DecodeStatus::BadVersion: ++stats_.rx_dropped_bad_version; break;
            case bridge_protocol::DecodeStatus::BadType: ++stats_.rx_dropped_bad_type; break;
            case bridge_protocol::DecodeStatus::BadCrc: ++stats_.rx_dropped_bad_crc; break;
        }
    }

    bool send_frame(const std::vector<std::uint8_t> &frame)
    {
        if (fd_ < 0)
        {
            ++stats_.tx_errors;
            last_error_ = "socket not open";
            return false;
        }
        const ssize_t n = ::send(fd_, frame.data(), frame.size(), MSG_DONTWAIT);
        if (n < 0)
        {
            if (errno == ECONNREFUSED)
            {
                // ROS 侧离线（ICMP port unreachable）：计数 + 限频 WARN 由插件层做
                ++stats_.tx_econnrefused;
            }
            ++stats_.tx_errors;
            last_error_ = std::string("send() failed: ") + std::strerror(errno);
            return false;
        }
        if (static_cast<std::size_t>(n) != frame.size())
        {
            ++stats_.tx_errors;
            last_error_ = "send() partial write";
            return false;
        }
        return true;
    }

    BridgeConfig config_;
    int fd_ = -1;
    BridgeStats stats_;
    std::string last_error_;
    std::chrono::steady_clock::time_point last_referee_tx_{};
    std::chrono::steady_clock::time_point last_target_tx_{};
};

} // namespace decision_bridge
