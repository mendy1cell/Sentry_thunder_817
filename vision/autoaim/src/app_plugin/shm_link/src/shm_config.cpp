#include "shm_link/shm_config.hpp"

#include <cmath>
#include <cstdlib>
#include <fstream>
#include <sstream>
#include <stdexcept>

#include <opencv2/core.hpp>
#include <opencv2/core/persistence.hpp>

#include "common/paths.hpp"

namespace shm_link
{
namespace
{
void read_double(const cv::FileStorage &fs, const char *key, double lo, double hi, double &out)
{
    const cv::FileNode node = fs[key];
    if (node.empty())
        return;
    double value = 0.0;
    node >> value;
    if (!std::isfinite(value) || value < lo || value > hi)
        throw std::runtime_error(std::string("[ShmLink] config '") + key + "' out of range");
    out = value;
}
void read_name(const cv::FileStorage &fs, const char *key, std::string &out)
{
    const cv::FileNode node = fs[key];
    if (node.empty())
        return;
    if (!node.isString())
        throw std::runtime_error(std::string("[ShmLink] config '") + key + "' must be a string");
    std::string value;
    node >> value;
    if (value.size() < 2 || value[0] != '/' || value.find('/', 1) != std::string::npos)
        throw std::runtime_error(std::string("[ShmLink] config '") + key +
                                 "' must look like /name");
    out = value;
}
}  // namespace

ShmLinkConfig parse_shm_link_config(const std::string &json_text)
{
    ShmLinkConfig config;
    if (json_text.find_first_not_of(" \t\r\n") == std::string::npos)
        return config;
    cv::FileStorage fs;
    try
    {
        fs.open(json_text, cv::FileStorage::READ | cv::FileStorage::MEMORY);
    }
    catch (const cv::Exception &e)
    {
        throw std::runtime_error(std::string("[ShmLink] malformed config: ") + e.what());
    }
    if (!fs.isOpened())
        throw std::runtime_error("[ShmLink] failed to parse config");
    read_name(fs, "b2v_name", config.b2v_name);
    read_name(fs, "v2b_name", config.v2b_name);
    read_double(fs, "attitude_time_offset_s", -0.5, 0.5, config.attitude_time_offset_s);
    read_double(fs, "max_extrapolation_s", 0.0, 0.1, config.max_extrapolation_s);
    read_double(fs, "attach_retry_s", 0.05, 60.0, config.attach_retry_s);
    read_double(fs, "heartbeat_period_s", 0.001, 0.02, config.heartbeat_period_s);
    return config;
}

ShmLinkConfig load_shm_link_config(const std::filesystem::path &path)
{
    std::ifstream file(path);
    if (!file)
        return ShmLinkConfig{};
    std::ostringstream buffer;
    buffer << file.rdbuf();
    return parse_shm_link_config(buffer.str());
}

std::filesystem::path default_shm_link_config_path()
{
    return common::pluginConfigPath("ShmLink.json");
}

void mark_shm_decoder_active()
{
    ::setenv(kShmDecoderEnv, "1", 1);
}

bool shm_decoder_active()
{
    const char *value = std::getenv(kShmDecoderEnv);
    return value != nullptr && value[0] == '1';
}

}  // namespace shm_link
