#include "camera_manager_plugins.hpp"

#include <sys/stat.h>

#include <filesystem>
#include <stdexcept>

#include <glog/logging.h>

#include "common/paths.hpp"

namespace app_plugin
{

HikCameraManagerBase::HikCameraManagerBase(std::string register_name, const char *image_topic)
    : register_name_(std::move(register_name)), image_topic_(image_topic)
{
}

HikCameraManagerBase::~HikCameraManagerBase() = default;

void HikCameraManagerBase::declare(app::Context &context)
{
    // Compile-time topic constants (G6) — config files must never pick topics.
    context.declare_input_channel<ECSData>(this, plugin_topics::kEcs);
    context.declare_output_buffer<InputFrame>(this, image_topic_);

    // Config parse + validation inside declare() (fail-fast before any thread
    // starts, src/app_plugin/README.md §1.1). Config root is located
    // executable-relative, aligned with main.cpp:179-181 (output/app →
    // <repo>/config).
    const std::filesystem::path repo_root = common::executableRoot();
    config_path_ = (repo_root / "config" / "plugins" / (register_name_ + ".json")).string();

    // Throws std::runtime_error on missing/invalid fields → clean startup abort.
    CameraParameters params = parseCameraParameters(config_path_);

    const std::filesystem::path camera_info_file = repo_root / params.camera_info_path;
    if (!std::filesystem::exists(camera_info_file))
        throw std::runtime_error("[" + register_name_ + "] camera_info file not found: " +
                                 camera_info_file.string());

    struct stat config_state;
    if (::stat(config_path_.c_str(), &config_state) == 0)
        config_mtime_ = config_state.st_mtime;

    // SDK calls stay in the first process() (README §1.2); declare() only
    // parses, validates and constructs the (SDK-free) camera object.
    camera_ = std::make_unique<HikCamera>(params, register_name_);

    LOG(INFO) << "[" << register_name_ << "] config ok: serial='" << params.serial_number
              << "' exposure=" << params.exposure_time << "us gain=" << params.gain
              << " roi=(" << params.roi_offset_x << "," << params.roi_offset_y << " "
              << params.roi_width << "x" << params.roi_height << ") fps=" << params.frame_rate
              << " camera_info=" << params.camera_info_path;
}

void HikCameraManagerBase::process(const app::Context &context)
{
    // G8: no exception may escape process() — the runtime thread is a bare
    // while(true) and any escape std::terminate()s the whole app.
    try
    {
        if (!camera_)
            return;

        // Endpoint caches (members: front/rear instances are distinct objects).
        if (!frame_pub_)
            frame_pub_.emplace(context.get_buffer_publisher<InputFrame>(this, image_topic_));
        if (!ecs_sub_)
            ecs_sub_.emplace(context.get_channel_subscriber<ECSData>(this, plugin_topics::kEcs));

        if (!camera_->isOpen())
        {
            // Non-blocking reopen state machine, paced at 1 Hz (rm reopen
            // semantics, rm_serial_driver.cpp:1004-1019 rhythm). Each failed
            // tryOpen() logs the rate-limited "device not found by serial".
            const auto now = std::chrono::steady_clock::now();
            if (now - last_open_attempt_ >= std::chrono::seconds(1))
            {
                last_open_attempt_ = now;
                if (camera_->tryOpen())
                {
                    frame_count_ = 0;
                    last_tick_ = timetool::now();
                }
            }
            return; // process() must return every round
        }

        // The single blocking wait of this plugin (G11): SDK frame arrival
        // drives the pipeline; the ECS channel is only polled below.
        cv::Mat image;
        timetool::Timestamp stamp{};
        if (!camera_->getFrame(image, stamp))
            return; // getFrame() already handled restart/close (G8)

        InputFrame frame;
        frame.timestamp = stamp; // frame receipt time, shared clock with ECSData
        // Non-blocking latest-value snapshot — never gates acquisition (G11).
        if (const auto ecs = ecs_sub_->try_get_new())
            last_ecs_ = *ecs;
        frame.ecs_data = last_ecs_;
        frame.img = std::move(image);
        frame_pub_->push(std::move(frame));
        ++frame_count_;

        tickOneHz();
    }
    catch (const std::exception &e)
    {
        LOG(WARNING) << "[" << register_name_ << "] process exception: " << e.what();
    }
    catch (...)
    {
        LOG(WARNING) << "[" << register_name_ << "] process exception: unknown error";
    }
}

void HikCameraManagerBase::tickOneHz()
{
    const auto now = timetool::now();
    if (timetool::minus_ms(now, last_tick_) < 1000.0)
        return;

    // Capture fps observability (replaces the ROS /camera_fps topic; skip the
    // first partial window).
    if (last_tick_ != timetool::Timestamp{})
        LOG(INFO) << "[" << register_name_ << "] capture fps ≈ " << frame_count_;
    frame_count_ = 0;
    last_tick_ = now;

    // Exposure/gain hot tuning (G11): reload on JSON mtime change, same
    // semantics as ReJson::updateJson (src/core/utility/config_loader).
    struct stat config_state;
    if (::stat(config_path_.c_str(), &config_state) != 0)
        return;
    if (config_state.st_mtime == config_mtime_)
        return;
    config_mtime_ = config_state.st_mtime;

    try
    {
        const CameraParameters fresh = parseCameraParameters(config_path_);
        if (fresh.exposure_time != camera_->parameters().exposure_time)
        {
            if (camera_->setExposure(fresh.exposure_time))
                LOG(INFO) << "[" << register_name_ << "] hot-reloaded exposure_time="
                          << fresh.exposure_time << "us";
        }
        if (fresh.gain != camera_->parameters().gain)
        {
            if (camera_->setGain(fresh.gain))
                LOG(INFO) << "[" << register_name_ << "] hot-reloaded gain=" << fresh.gain;
        }
    }
    catch (const std::exception &e)
    {
        // A broken edit must not take the camera down — keep current values.
        LOG(WARNING) << "[" << register_name_ << "] config hot reload rejected: " << e.what();
    }
}

} // namespace app_plugin
