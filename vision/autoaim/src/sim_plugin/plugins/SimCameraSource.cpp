// SimCameraSource —— 仿真版 CameraManager（前相机）。
//
// 实车: 海康相机取流 -> InputFrame{ecs_data 快照, timestamp, img(ROI 裁切后的 RGB8)} -> image_front。
// 仿真: 向 rm_aim_sim 请求渲染帧 -> 同样的 InputFrame -> image_front，ThunderDetector 无感知。
//
// 要点:
//   * 姿态必须用"该帧采样时刻"的云台角（frame 元数据），不能用最新 state 覆盖，
//     否则图像与姿态错位会直接变成 PnP/跟踪误差；
//   * 时间戳 = 仿真时间映射（SimHub::toTimestamp），ecs_data.timestamp 同一时基；
//   * ROI 裁切与实车相机的硬件 AOI 对齐（默认 0,112 1440x800），ThunderDetector 的
//     roi_offset_y=112 还原就不用改，网络输入分布也与实车一致；
//   * 通道顺序是 RGB（和海康插件一致，ThunderDetector 内部再 RGB2BGR）。别在这里转 BGR；
//   * 取图是"请求-应答"模式，天然限速，不会积压；每次请求确认上一帧已拷贝完毕。

#include <chrono>
#include <optional>
#include <thread>

#include <glog/logging.h>
#include <opencv2/core.hpp>

#include "CameraManager.hpp"
#include "class_loader.hpp"
#include "plugin_topics.hpp"
#include "sim_hub.hpp"

namespace sim_plugin
{

class SimCameraSource final : public CameraManager
{
public:
    void declare(app::Context &context) override
    {
        // 与真相机相同的接线: 订阅 ecs 通道（保持拓扑一致），发布 image_front。
        context.declare_input_channel<ECSData>(this, plugin_topics::kEcs);
        context.declare_output_buffer<InputFrame>(this, plugin_topics::kImageFront);

        roi_ = SimHub::instance().configure().camera_roi;
        LOG(INFO) << "[SimCameraSource] declare OK: " << plugin_topics::kEcs << " -> " << plugin_topics::kImageFront
                  << " roi=(" << roi_.offset_x << "," << roi_.offset_y << " " << roi_.width << "x" << roi_.height
                  << ") (simulator replaces Hik camera; never list together with CameraManager)";
    }

    void process(const app::Context &context) override
    {
        try
        {
            if (!frame_pub_)
                frame_pub_.emplace(context.get_buffer_publisher<InputFrame>(this, plugin_topics::kImageFront));

            SimHub &hub = SimHub::instance();
            const auto client = hub.client();
            if (!client)
            {
                std::this_thread::sleep_for(std::chrono::milliseconds(100));
                return;
            }

            client->requestFrame();
            auto frame = client->tryFrame();
            if (!frame)
            {
                std::this_thread::sleep_for(std::chrono::milliseconds(1));
                return;
            }

            cv::Mat image = cropToRoi(frame->rgb);
            if (image.empty())
                return;

            const link::Sample &sample = frame->sample;
            InputFrame out;
            out.ecs_data.enemy_color = sample.target_team == "blue" ? MyColor::Blue : MyColor::Red;
            out.ecs_data.mode = AimMode::AutoAim;
            out.ecs_data.is_start = true;
            out.ecs_data.is_ready = true;
            out.ecs_data.yaw = sample.gimbal.yaw;
            out.ecs_data.pitch = sample.gimbal.pitch;
            out.ecs_data.roll = 0.0;
            out.ecs_data.timestamp = hub.toTimestamp(sample);
            out.timestamp = out.ecs_data.timestamp;
            out.img = std::move(image);
            frame_pub_->push(std::move(out));

            ++frame_count_;
            logIfDue(sample);
        }
        catch (const std::exception &e)
        {
            const auto now = std::chrono::steady_clock::now();
            if (now - last_warn_ >= std::chrono::seconds(1))
            {
                last_warn_ = now;
                LOG(WARNING) << "[SimCameraSource] " << e.what();
            }
            std::this_thread::sleep_for(std::chrono::milliseconds(50));
        }
        catch (...)
        {
            LOG(WARNING) << "[SimCameraSource] unknown exception in process() (suppressed)";
            std::this_thread::sleep_for(std::chrono::milliseconds(50));
        }
    }

private:
    cv::Mat cropToRoi(const cv::Mat &full)
    {
        if (roi_.width == 0 || roi_.height == 0)
            return full;
        const cv::Rect rect(roi_.offset_x, roi_.offset_y, roi_.width, roi_.height);
        if ((rect & cv::Rect(0, 0, full.cols, full.rows)) != rect)
        {
            const auto now = std::chrono::steady_clock::now();
            if (now - last_warn_ >= std::chrono::seconds(1))
            {
                last_warn_ = now;
                LOG(WARNING) << "[SimCameraSource] camera_roi (" << rect.x << "," << rect.y << " " << rect.width
                             << "x" << rect.height << ") exceeds simulator frame " << full.cols << "x"
                             << full.rows << "; frame dropped";
            }
            return {};
        }
        return full(rect).clone(); // 连续内存，和相机 SDK 出的图一致
    }

    void logIfDue(const link::Sample &sample)
    {
        const auto now = std::chrono::steady_clock::now();
        if (now - last_log_ < std::chrono::seconds(1))
            return;
        LOG(INFO) << "[SimCameraSource] fps=" << (frame_count_ - last_log_count_) << " sim_time=" << sample.sim_time
                  << " gimbal(yaw=" << sample.gimbal.yaw << ", pitch=" << sample.gimbal.pitch << ")";
        last_log_ = now;
        last_log_count_ = frame_count_;
    }

    CameraRoi roi_;
    std::optional<LatestBuffer<InputFrame>::Publisher> frame_pub_;
    std::uint64_t frame_count_ = 0;
    std::uint64_t last_log_count_ = 0;
    std::chrono::steady_clock::time_point last_log_{};
    std::chrono::steady_clock::time_point last_warn_{};
};

} // namespace sim_plugin

REGISTER_PLUGIN("SimCameraSource", sim_plugin::SimCameraSource)
