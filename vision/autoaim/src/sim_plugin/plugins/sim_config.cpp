#include "sim_config.hpp"

#include <cmath>
#include <stdexcept>

#include <opencv2/core.hpp>
#include <opencv2/core/persistence.hpp>

namespace sim_plugin
{

namespace
{

template <typename T>
void readOptional(const cv::FileNode &parent, const char *key, T &value)
{
    const cv::FileNode node = parent[key];
    if (!node.empty())
        node >> value;
}

[[noreturn]] void fail(const std::filesystem::path &path, const std::string &message)
{
    throw std::runtime_error("[SimLink] " + message + " (" + path.string() + ")");
}

} // namespace

SimConfig loadSimConfig(const std::filesystem::path &path)
{
    cv::FileStorage fs;
    try
    {
        fs.open(path.string(), cv::FileStorage::READ);
    }
    catch (const cv::Exception &e)
    {
        fail(path, std::string("malformed config: ") + e.what());
    }
    if (!fs.isOpened())
        fail(path, "cannot open config");

    SimConfig config;
    const cv::FileNode root = fs.root();

    readOptional(root, "channel", config.channel);
    readOptional(root, "command_rate_hz", config.command_rate_hz);
    readOptional(root, "packet_timeout", config.packet_timeout);
    int use_sim_weapon = config.use_sim_weapon ? 1 : 0;
    readOptional(root, "use_sim_weapon", use_sim_weapon);
    config.use_sim_weapon = use_sim_weapon != 0;

    if (config.channel.empty() || config.channel.size() > 80)
        fail(path, "'channel' must be 1-80 characters");
    if (!(config.command_rate_hz >= 10.0 && config.command_rate_hz <= 1000.0))
        fail(path, "'command_rate_hz' must be in [10, 1000]");
    if (!(config.packet_timeout > 0.0 && config.packet_timeout <= 5.0))
        fail(path, "'packet_timeout' must be in (0, 5] seconds");

    const cv::FileNode roi = root["camera_roi"];
    if (!roi.empty())
    {
        readOptional(roi, "offset_x", config.camera_roi.offset_x);
        readOptional(roi, "offset_y", config.camera_roi.offset_y);
        readOptional(roi, "width", config.camera_roi.width);
        readOptional(roi, "height", config.camera_roi.height);
    }
    if (config.camera_roi.offset_x < 0 || config.camera_roi.offset_y < 0 || config.camera_roi.width < 0 ||
        config.camera_roi.height < 0)
        fail(path, "'camera_roi' values must be non-negative");

    const cv::FileNode mcu = root["mcu"];
    if (!mcu.empty())
    {
        mcu::AutoAimConfig &a = config.mcu;
        mcu::SolverConfig &s = a.solver;
        double fire_continue_ms = a.fire_continue_s * 1000.0;
        readOptional(mcu, "v0", s.v0);
        readOptional(mcu, "k", s.k);
        readOptional(mcu, "gravity", s.gravity);
        readOptional(mcu, "s_static", s.s_static);
        readOptional(mcu, "z_static", s.z_static);
        readOptional(mcu, "bias_time_ms", s.bias_time_ms);
        readOptional(mcu, "yaw_offset", s.yaw_offset);
        readOptional(mcu, "pitch_offset", s.pitch_offset);
        readOptional(mcu, "max_aim_error_pitch", a.max_aim_error_pitch);
        readOptional(mcu, "max_aim_error_yaw", a.max_aim_error_yaw);
        readOptional(mcu, "max_fire_face_angle", a.max_fire_face_angle);
        readOptional(mcu, "fire_continue_ms", fire_continue_ms);
        a.fire_continue_s = fire_continue_ms / 1000.0;
    }

    const mcu::SolverConfig &s = config.mcu.solver;
    if (!(s.v0 > 1.0f && s.v0 < 100.0f))
        fail(path, "'mcu.v0' must be in (1, 100) m/s");
    if (!(s.k >= 0.0f && s.k < 1.0f))
        fail(path, "'mcu.k' must be in [0, 1)");
    if (!(s.gravity > 0.0f && s.gravity < 20.0f))
        fail(path, "'mcu.gravity' must be in (0, 20) m/s^2");
    if (!(s.bias_time_ms >= 0 && s.bias_time_ms <= 500))
        fail(path, "'mcu.bias_time_ms' must be in [0, 500]");
    if (!std::isfinite(s.s_static) || !std::isfinite(s.z_static) || !std::isfinite(s.yaw_offset) ||
        !std::isfinite(s.pitch_offset))
        fail(path, "mcu offsets must be finite");
    if (config.mcu.fire_continue_s < 0.0)
        fail(path, "'mcu.fire_continue_ms' must be non-negative");

    return config;
}

} // namespace sim_plugin
