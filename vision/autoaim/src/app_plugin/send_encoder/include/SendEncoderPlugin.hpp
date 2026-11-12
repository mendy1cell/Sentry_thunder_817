#pragma once

// SendEncoder 插件（T8）：串口发送端。
//   fire（kFire，阻塞 wait_pop）→ 0xA5 编码 → SerialPort(Direction::Write) 写出
//   chassis_cmd（kChassisCmd，非阻塞 try_pop，桥未配置时永空合法）→ 0xA4 + 0xA3
// 阻塞契约（G13）：每轮至多一个阻塞点（fire wait_pop），其余全部 try 轮询。
// 错误契约（G8）：declare() 内配置解析+校验 fail-fast；串口打开/重连放
// process() 内非阻塞状态机；任何异常不得逃出 process()。

#include <chrono>
#include <cstdint>
#include <memory>
#include <string>
#include <vector>

#include "SendEncoder.hpp"
#include "context.hpp"
#include "serial_port.hpp"
#include "switch_config/switch_config.hpp"
#include "type/ChassisCommand.hpp"
#include "type/FireResult.hpp"

namespace app_plugin
{

class SendEncoderPlugin final : public ::SendEncoder
{
public:
    void declare(app::Context &context) override;
    void process(const app::Context &context) override;

private:
    // 编码帧入队（同源 CRC 自检；backlog 上限防设备长期缺席时无界增长）
    void queue_tx(std::vector<std::uint8_t> &&frame);
    // 循环写完不丢字节：EAGAIN 残余留在 pending_ 下轮补写；硬错误/端口关闭时
    // 丢弃积压（对齐原 sendData* 异常路径丢包 + reopenPort 语义）
    void flush_pending();
    // 串口健康维护：update() 1Hz 限频重连（含 USB 重枚举按路径重试）+ 无设备限频 WARN
    void maintain_port();
    // 每 100 包 glog 汇总（发送字节计数 / CRC 失败计数，替代原 /latency 可观测性）
    void log_stats_if_due();

    // declare() 解析并校验的配置（fail-fast，见 src/app_plugin/README.md §1）
    std::string device_path_;

    // 0xA5 协议方言（config/switches.json "dialect"）：declare() 阶段一次性
    // 读取并缓存（switch_cfg 进程内不热切），process() 编码时作为参数传入
    switch_cfg::Dialect dialect_ = switch_cfg::Dialect::Sentry;

    // process() 首轮惰性初始化；端点缓存用成员变量（禁用函数级 static）
    std::unique_ptr<::LatestBuffer<FireResult>::Subscriber> fire_input_;
    std::unique_ptr<::LatestBuffer<ChassisCommand>::Subscriber> chassis_input_;
    std::unique_ptr<SerialPort> port_;

    // EAGAIN 补写缓冲（上限约 150 帧，有界）
    std::vector<std::uint8_t> pending_;
    static constexpr std::size_t kMaxPendingBytes = 8192;

    // 打点计数
    std::uint64_t packets_encoded_ = 0;
    std::uint64_t bytes_written_ = 0;
    std::uint64_t crc_failures_ = 0;
    std::uint64_t dropped_packets_ = 0;
    std::uint64_t dropped_bytes_ = 0;
    std::uint64_t next_stats_packet_ = 100;
    std::chrono::steady_clock::time_point last_device_warn_{};
};

} // namespace app_plugin
