#include "SendEncoderPlugin.hpp"

#include "class_loader.hpp"
#include "common/paths.hpp"
#include "packet_encoder.hpp"
#include "plugin_topics.hpp"
#include "protocol/crc.hpp"
#include "rune/rune_mode.hpp"

#include <filesystem>
#include <stdexcept>
#include <utility>

#include <glog/logging.h>
#include <opencv2/core/persistence.hpp>

using send_encoder::PacketEncoder;

void app_plugin::SendEncoderPlugin::declare(app::Context &context)
{
    // 具名 topic（plugin_topics.hpp 编译期常量，单一事实来源）：
    // 基类默认 fire 输入改具名 + 新增底盘指令输入（桥未配置时永空合法）。
    context.declare_input_buffer<FireResult>(this, plugin_topics::kFire);
    context.declare_input_buffer<ChassisCommand>(this, plugin_topics::kChassisCmd);

    // 配置解析+校验（主线程 fail-fast；路径定位统一走 common/paths.hpp）
    const auto config_path = common::pluginConfigPath("SendEncoder.json");

    cv::FileStorage config(config_path.string(), cv::FileStorage::READ);
    if (!config.isOpened())
        throw std::runtime_error("[SendEncoder] cannot open config: " + config_path.string());

    std::string device;
    config["device"] >> device;
    int baud = 0;
    const cv::FileNode baud_node = config["baud"];
    if (!baud_node.empty())
        baud_node >> baud;

    if (device.empty())
        throw std::runtime_error("[SendEncoder] config 'device' must be a non-empty string: " +
                                 config_path.string());
    if (baud != 115200)
        throw std::runtime_error("[SendEncoder] config 'baud' must be 115200 "
                                  "(frozen 115200 8N1; termios authority is the shared SerialPort): " +
                                  config_path.string());

    device_path_ = device;

    // 0xA5 协议方言（config/switches.json "dialect"，多车部署核心适配点）：
    // declare() 阶段调用一次 switch_cfg::dialect()——文件在但 dialect 值非法
    // 时它抛 [SwitchConfig] 异常，此处不接 = 启动干净中止（G8 fail-fast）；
    // 文件整体缺失则 fail-open 回退 Sentry（老车零影响）。
    dialect_ = switch_cfg::dialect();
    LOG(INFO) << "[SendEncoder] protocol dialect = " << switch_cfg::dialectName()
              << (dialect_ == switch_cfg::Dialect::Warehouse
                      ? " (warehouse 车: 0xA5 byte1 = tracking bit0 | id bits1-3 | "
                        "armors_num bits4-6 | bit7=0, 无 allow_fire 位——发火决策在 MCU 侧; "
                        "authority: thunde_warehouse_2025 gimbal/Task/Usart_task.h)"
                      : " (sentry 车: 0xA5 byte1 = tracking bit0 | allow_fire bit1 | "
                         "id bits2-4 | armors_num bits5-7; "
                         "authority: thunder_sentry_new404 usb_task.h)");
}

void app_plugin::SendEncoderPlugin::process(const app::Context &context)
{
    // G8 错误契约：runtime 调度线程为裸 while(true)，任何异常逃逸 = std::terminate
    try
    {
        // 惰性端点缓存（成员变量，非函数级 static）
        if (!fire_input_)
        {
            fire_input_ = std::make_unique<::LatestBuffer<FireResult>::Subscriber>(
                context.get_buffer_subscriber<FireResult>(this, plugin_topics::kFire));
            chassis_input_ = std::make_unique<::LatestBuffer<ChassisCommand>::Subscriber>(
                context.get_buffer_subscriber<ChassisCommand>(this, plugin_topics::kChassisCmd));
        }
        // 驱动打开放首次 process()（共享串口工具，Write 方向；termios 单一权威）
        if (!port_)
            port_ = std::make_unique<SerialPort>(device_path_, SerialPort::Direction::Write);

        // 1) 串口健康维护（无设备限频 WARN + update() 1Hz 重连）+ 先清补写积压
        maintain_port();
        flush_pending();

        // 2) fire 非阻塞轮询（AttachTo 伴随插件不得阻塞线程组）：
        //    本组唯一阻塞点是 PlannerControl 的 track wait_pop；
        //    这里若 wait_pop 等待 fire（上游未开火时永空）会把
        //    PlannerControl 饿死，整组死锁。无 fire 时跳过编码，
        //    继续底盘轮询与积压补写。
        //    T11 rune 分支：rune mode → 0xA6；AutoAim → 0xA5（G19 门控最前）。
        if (const auto fire_opt = fire_input_->try_pop())
        {
            const FireResult & fire = *fire_opt;
            if (rune::isRuneMode(fire.mode))
            {
                // 丢失符目标时故意不发 0xA6（勿"修复"成无条件发送）：全零 yaw/pitch
                // 会让云台回零猛晃；跳过本帧让 MCU 保持上一帧有效命令，目标重现后自动恢复。
                if (fire.is_find_buff)
                    queue_tx(PacketEncoder::encode_rune(fire));
            }
            else
            {
                // 0xA5 双方言编码：byte1 位域按 declare() 缓存的部署方言分支
                queue_tx(PacketEncoder::encode_vision(fire, dialect_));
            }
        }

        // 3) 底盘指令非阻塞轮询（DecisionBridge 未配置时永空合法）
        if (const auto chassis_cmd = chassis_input_->try_pop())
        {
            queue_tx(PacketEncoder::encode_chassis(*chassis_cmd));
            queue_tx(PacketEncoder::encode_robot_control(*chassis_cmd));
        }

        // 4) 尽力写出：EAGAIN 残余留在 pending_ 下轮补写（循环写完不丢字节）
        flush_pending();

        // 5) 每 100 包 glog 汇总
        log_stats_if_due();
    }
    catch (const std::exception &ex)
    {
        LOG(ERROR) << "[SendEncoder] process error: " << ex.what();
    }
    catch (...)
    {
        LOG(ERROR) << "[SendEncoder] process error: unknown exception";
    }
}

void app_plugin::SendEncoderPlugin::queue_tx(std::vector<std::uint8_t> &&frame)
{
    if (frame.empty())
        return;

    // 发送前同源 CRC 自检：失败帧绝不上线（CRC 失败计数随 100 包汇总打出）
    if (!crc16::Verify_CRC16_Check_Sum(frame.data(), static_cast<std::uint32_t>(frame.size())))
    {
        ++crc_failures_;
        return;
    }

    if (pending_.size() + frame.size() > kMaxPendingBytes)
    {
        // 设备长期缺席 / 内核发送缓冲持续满：丢新包保持内存有界
        // （等价原 sendData* 异常路径丢包语义）
        ++dropped_packets_;
        return;
    }

    pending_.insert(pending_.end(), frame.begin(), frame.end());
    ++packets_encoded_;
}

void app_plugin::SendEncoderPlugin::flush_pending()
{
    if (pending_.empty())
        return;

    if (!port_ || !port_->is_open())
    {
        // 端口不可写：积压丢弃，等 maintain_port() 重连（原 reopenPort 语义）
        dropped_bytes_ += pending_.size();
        pending_.clear();
        return;
    }

    std::size_t offset = 0;
    while (offset < pending_.size())
    {
        const int n = port_->write(pending_.data() + offset, pending_.size() - offset);
        if (n < 0)
        {
            // 硬错误：SerialPort 已自关闭并交由重连状态机接管，剩余字节丢弃
            dropped_bytes_ += pending_.size() - offset;
            pending_.clear();
            return;
        }
        if (n == 0)
            break; // EAGAIN：本轮到此为止，残余下轮补写，不丢字节
        offset += static_cast<std::size_t>(n);
        bytes_written_ += static_cast<std::uint64_t>(n);
    }

    pending_.erase(pending_.begin(),
                   pending_.begin() + static_cast<std::ptrdiff_t>(offset));
}

void app_plugin::SendEncoderPlugin::maintain_port()
{
    if (!port_ || port_->is_open())
        return;

    if (port_->update()) // 内部 1Hz 限频重开（含 USB 重枚举按路径重试）
    {
        LOG(INFO) << "[SendEncoder] serial device reopened: " << port_->device_path();
        return;
    }

    const auto now = std::chrono::steady_clock::now();
    if (now - last_device_warn_ >= std::chrono::seconds(1))
    {
        last_device_warn_ = now;
        LOG(WARNING) << "[SendEncoder] serial device unavailable (retrying at 1Hz): "
                     << port_->device_path() << ": " << port_->last_error();
    }
}

void app_plugin::SendEncoderPlugin::log_stats_if_due()
{
    if (packets_encoded_ < next_stats_packet_)
        return;

    LOG(INFO) << "[SendEncoder] tx stats: packets=" << packets_encoded_
              << ", bytes_written=" << bytes_written_
              << ", crc_failures=" << crc_failures_
              << ", dropped_packets=" << dropped_packets_
              << ", dropped_bytes=" << dropped_bytes_
              << ", pending_bytes=" << pending_.size();
    next_stats_packet_ += 100;
}

REGISTER_PLUGIN("SendEncoder", app_plugin::SendEncoderPlugin)
