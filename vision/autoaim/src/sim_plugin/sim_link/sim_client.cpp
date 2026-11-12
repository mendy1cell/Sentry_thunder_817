// 改写自 rm_aim_sim examples/cpp/sim_client_demo.cpp（MIT License），见头文件说明。
#include "sim_client.hpp"

#include <fcntl.h>
#include <sys/file.h>
#include <sys/stat.h>
#include <unistd.h>

#include <algorithm>
#include <cerrno>
#include <chrono>
#include <cmath>
#include <initializer_list>
#include <mutex>
#include <regex>
#include <stdexcept>

#include <nlohmann/json.hpp>
#include <opencv2/imgproc.hpp>

namespace sim_plugin::link
{

using Json = nlohmann::json;
using Clock = std::chrono::steady_clock;
using namespace std::chrono_literals;

namespace
{

constexpr const char *kProtocol = "rm_aim_sim/2";

// 按路径取数值，缺失/类型不对返回默认值。
double numberAt(const Json &root, std::initializer_list<const char *> path, double fallback)
{
    const Json *node = &root;
    for (const char *key : path)
    {
        if (!node->is_object())
            return fallback;
        const auto it = node->find(key);
        if (it == node->end())
            return fallback;
        node = &*it;
    }
    return node->is_number() ? node->get<double>() : fallback;
}

std::string stringAt(const Json &root, std::initializer_list<const char *> path)
{
    const Json *node = &root;
    for (const char *key : path)
    {
        if (!node->is_object())
            return {};
        const auto it = node->find(key);
        if (it == node->end())
            return {};
        node = &*it;
    }
    return node->is_string() ? node->get<std::string>() : std::string{};
}

bool boolAt(const Json &root, std::initializer_list<const char *> path, bool fallback)
{
    const Json *node = &root;
    for (const char *key : path)
    {
        if (!node->is_object())
            return fallback;
        const auto it = node->find(key);
        if (it == node->end())
            return fallback;
        node = &*it;
    }
    return node->is_boolean() ? node->get<bool>() : fallback;
}

// 这些量任何一项变化，旧图像/旧跟踪状态都不能继续用。
Json contextOf(const Json &packet)
{
    const Json empty = Json::object();
    const auto field = [&](const Json &object, const char *key) -> Json {
        return object.is_object() && object.contains(key) ? object.at(key) : Json();
    };
    const Json camera = field(packet, "camera");
    const Json ipc = field(packet, "ipc");
    return Json::array({field(packet, "publisher_id"), field(packet, "session_id"),
                        field(packet, "appearance"), field(packet, "paused"), field(ipc, "enabled"),
                        field(camera, "width"), field(camera, "height"), field(camera, "K"),
                        field(camera, "distortion"), field(camera, "R_camera2gimbal"),
                        field(camera, "t_camera2gimbal")});
}

Sample parseSample(const Json &packet, std::uint64_t generation)
{
    Sample s;
    s.generation = generation;
    s.session_id = stringAt(packet, {"session_id"});
    s.sim_time = numberAt(packet, {"sim_time"}, 0.0);
    s.paused = boolAt(packet, {"paused"}, false);
    s.control_enabled = boolAt(packet, {"ipc", "enabled"}, false);
    s.gimbal.yaw = numberAt(packet, {"gimbal", "yaw"}, 0.0);
    s.gimbal.pitch = numberAt(packet, {"gimbal", "pitch"}, 0.0);
    s.gimbal.yaw_vel = numberAt(packet, {"gimbal", "yaw_vel"}, 0.0);
    s.gimbal.pitch_vel = numberAt(packet, {"gimbal", "pitch_vel"}, 0.0);
    s.weapon.speed = numberAt(packet, {"weapon", "speed"}, s.weapon.speed);
    s.weapon.rate = numberAt(packet, {"weapon", "rate"}, s.weapon.rate);
    s.weapon.delay = numberAt(packet, {"weapon", "delay"}, s.weapon.delay);
    s.weapon.barrel_length = numberAt(packet, {"weapon", "barrel_length"}, s.weapon.barrel_length);
    s.weapon.gravity = numberAt(packet, {"weapon", "gravity"}, s.weapon.gravity);
    s.target_team = stringAt(packet, {"appearance", "team"});
    s.target_robot = stringAt(packet, {"appearance", "robot"});
    s.image_width = static_cast<int>(numberAt(packet, {"camera", "width"}, 0.0));
    s.image_height = static_cast<int>(numberAt(packet, {"camera", "height"}, 0.0));
    return s;
}

void readAll(int fd, void *output, size_t bytes)
{
    auto data = static_cast<char *>(output);
    while (bytes)
    {
        const auto count = ::read(fd, data, bytes);
        if (count < 0 && errno == EINTR)
            continue;
        if (count <= 0)
            throw std::runtime_error("Incomplete file read");
        data += count;
        bytes -= static_cast<size_t>(count);
    }
}

} // namespace

struct SimClient::Impl
{
    int directory = -1;
    int lock = -1;

    mutable std::mutex mutex; // 保护下面全部可变状态
    Json state = Json::object();
    Sample sample;
    Json context = Json::array();
    std::uint64_t generation = 0;
    Clock::time_point last_state{};
    std::string request;
    std::string token;
    std::string sequence_session;
    std::int64_t sequence = 0;
    std::uint64_t request_count = 0;
    Clock::time_point requested{};

    bool fresh() const { return !state.empty() && Clock::now() - last_state <= 200ms; }

    Json readJson(const char *filename) const
    {
        const int fd = ::openat(directory, filename, O_RDONLY | O_CLOEXEC | O_NOFOLLOW);
        if (fd < 0)
            return Json::object();
        struct stat info{};
        std::string data;
        try
        {
            if (::fstat(fd, &info) != 0 || !S_ISREG(info.st_mode) || info.st_size <= 0 ||
                info.st_size > 65536)
                throw std::runtime_error("Invalid JSON file size/type");
            data.resize(static_cast<size_t>(info.st_size));
            readAll(fd, data.data(), data.size());
        }
        catch (...)
        {
            ::close(fd);
            return Json::object();
        }
        ::close(fd);
        auto value = Json::parse(data, nullptr, false);
        return value.is_object() ? value : Json::object();
    }

    // 写同目录临时文件再原子 rename，仿真不会读到写了一半的文件。
    void writeJson(const char *filename, const Json &value) const
    {
        const std::string temporary = std::string(filename) + ".client.tmp";
        const int fd = ::openat(directory, temporary.c_str(),
                                O_CREAT | O_TRUNC | O_WRONLY | O_CLOEXEC | O_NOFOLLOW, 0600);
        if (fd < 0)
            throw std::runtime_error("Cannot create command/request temporary file");
        try
        {
            const auto data = value.dump();
            size_t written = 0;
            while (written < data.size())
            {
                const auto count = ::write(fd, data.data() + written, data.size() - written);
                if (count < 0 && errno == EINTR)
                    continue;
                if (count <= 0)
                    throw std::runtime_error("Incomplete file write");
                written += static_cast<size_t>(count);
            }
        }
        catch (...)
        {
            ::close(fd);
            ::unlinkat(directory, temporary.c_str(), 0);
            throw;
        }
        ::close(fd);
        if (::renameat(directory, temporary.c_str(), directory, filename) != 0)
            throw std::runtime_error("Cannot atomically publish command/request");
    }
};

SimClient::SimClient(const std::string &channel) : impl_(std::make_unique<Impl>())
{
    if (!std::regex_match(channel, std::regex("[A-Za-z0-9_-]{1,80}")))
        throw std::runtime_error("Invalid channel name: " + channel);
    const auto path = "/dev/shm/rm_aim_sim_" + channel;
    impl_->directory = ::open(path.c_str(), O_RDONLY | O_DIRECTORY | O_CLOEXEC | O_NOFOLLOW);
    if (impl_->directory < 0)
        throw std::runtime_error("Start the simulator first; cannot open " + path);
    struct stat info{};
    if (::fstat(impl_->directory, &info) != 0 || info.st_uid != ::getuid() || (info.st_mode & 0777) != 0700)
    {
        ::close(impl_->directory);
        throw std::runtime_error("IPC directory must belong to this UID with mode 0700: " + path);
    }
    impl_->lock = ::openat(impl_->directory, "client.lock", O_CREAT | O_RDWR | O_CLOEXEC | O_NOFOLLOW, 0600);
    if (impl_->lock < 0 || ::flock(impl_->lock, LOCK_EX | LOCK_NB) != 0)
    {
        if (impl_->lock >= 0)
            ::close(impl_->lock);
        ::close(impl_->directory);
        throw std::runtime_error("Cannot lock client.lock; another client owns channel '" + channel +
                                 "' (e.g. tools/control_demo.py still running)");
    }
    impl_->token = std::to_string(::getpid()) + "-" + std::to_string(Clock::now().time_since_epoch().count());
}

SimClient::~SimClient()
{
    try
    {
        send(false, false, 0.0, 0.0);
    }
    catch (...)
    {
    }
    ::close(impl_->lock);
    ::close(impl_->directory);
}

bool SimClient::pollState()
{
    Impl &m = *impl_;
    Json value = m.readJson("state.json");
    if (value.value("protocol", "") != kProtocol || value.value("type", "") != "state")
        return false;
    if (!value.contains("wall_unix_sec") || !value.at("wall_unix_sec").is_number())
        return false;

    const double wall =
        std::chrono::duration<double>(std::chrono::system_clock::now().time_since_epoch()).count();
    const double age = wall - value.at("wall_unix_sec").get<double>();
    if (!std::isfinite(age) || age < -0.1 || age > 0.25)
        return false;

    std::lock_guard<std::mutex> guard(m.mutex);
    if (!m.state.empty() && value.contains("publisher_id") && value.contains("publication") &&
        value.at("publisher_id") == m.state.value("publisher_id", Json()) &&
        value.at("publication") == m.state.value("publication", Json()))
        return false; // 同一次发布，不是新反馈

    Json context = contextOf(value);
    if (m.state.empty() || context != m.context)
    {
        ++m.generation;
        m.request.clear();
        m.context = std::move(context);
    }
    m.sample = parseSample(value, m.generation);
    m.state = std::move(value);
    m.last_state = Clock::now();
    return true;
}

std::optional<Sample> SimClient::freshState() const
{
    std::lock_guard<std::mutex> guard(impl_->mutex);
    if (!impl_->fresh())
        return std::nullopt;
    return impl_->sample;
}

void SimClient::send(bool control, bool fire, double yaw, double pitch)
{
    Impl &m = *impl_;
    for (double number : {yaw, pitch})
        if (!std::isfinite(number) || std::abs(number) > 1000)
            throw std::runtime_error("Command contains invalid angle");

    std::lock_guard<std::mutex> guard(m.mutex);
    if (m.state.empty())
        return;
    const std::string session = m.state.value("session_id", "");
    if (m.sequence_session != session)
    {
        m.sequence_session = session;
        m.sequence = 0;
    }
    const std::int64_t last_seq = m.state.contains("ipc") && m.state.at("ipc").contains("last_seq") &&
                                          m.state.at("ipc").at("last_seq").is_number_integer()
                                      ? m.state.at("ipc").at("last_seq").get<std::int64_t>()
                                      : -1;
    m.sequence = std::max(m.sequence, last_seq + 1);
    if (m.sequence > 9007199254740991LL)
        throw std::runtime_error("Sequence exhausted");

    control = control && m.fresh() && !m.sample.paused && m.sample.control_enabled;
    fire = fire && control;
    m.writeJson("command.json",
                {{"protocol", kProtocol},
                 {"type", "command"},
                 {"publisher_id", m.state.value("publisher_id", "")},
                 {"session_id", session},
                 {"seq", m.sequence++},
                 {"control", control},
                 {"fire", fire},
                 {"yaw", yaw},
                 {"pitch", pitch},
                 {"yaw_vel", 0.0},
                 {"pitch_vel", 0.0},
                 {"yaw_acc", 0.0},
                 {"pitch_acc", 0.0}});
}

void SimClient::requestFrame()
{
    Impl &m = *impl_;
    std::lock_guard<std::mutex> guard(m.mutex);
    if (!m.request.empty() || !m.fresh())
        return;
    m.request = m.token + "-" + std::to_string(m.request_count++);
    m.requested = Clock::now();
    m.writeJson("request.json", {{"publisher_id", m.state.value("publisher_id", "")}, {"request_id", m.request}});
}

std::optional<Frame> SimClient::tryFrame()
{
    Impl &m = *impl_;
    std::string request;
    Json frame;
    std::string filename;
    int width = 0, height = 0, channels = 0;
    size_t bytes = 0;

    {
        std::lock_guard<std::mutex> guard(m.mutex);
        if (m.request.empty())
            return std::nullopt;
        if (Clock::now() - m.requested > 5s)
        {
            m.request.clear();
            throw std::runtime_error("Frame timeout: the simulator must run in graphical mode, not --headless");
        }
        frame = m.readJson("frame.json");
        if (frame.value("request_id", "") != m.request)
            return std::nullopt;
        if (!m.fresh() || frame.value("protocol", "") != kProtocol || frame.value("type", "") != "frame" ||
            contextOf(frame) != m.context)
        {
            m.request.clear();
            return std::nullopt;
        }
        const double age = m.sample.sim_time - numberAt(frame, {"sim_time"}, 0.0);
        if (!std::isfinite(age) || age > 0.2 || age < -0.1)
        {
            m.request.clear();
            return std::nullopt;
        }

        request = m.request;
        width = static_cast<int>(numberAt(frame, {"camera", "width"}, 0.0));
        height = static_cast<int>(numberAt(frame, {"camera", "height"}, 0.0));
        const std::string encoding = frame.value("encoding", "");
        channels = encoding == "rgb8" ? 3 : encoding == "rgba8" ? 4 : 0;
        filename = "frame-" + request + ".raw";
        if (!channels || width < 160 || width > 3840 || height < 120 || height > 2160 ||
            frame.value("frame_file", "") != filename)
            throw std::runtime_error("Invalid frame layout");
        bytes = static_cast<size_t>(width) * static_cast<size_t>(height) * static_cast<size_t>(channels);
        if (frame.value("image_bytes", static_cast<size_t>(0)) != bytes)
            throw std::runtime_error("Invalid image_bytes");
    }

    // 大文件读取不持锁，指令发送线程不被卡住。
    cv::Mat rgb;
    const int fd = ::openat(m.directory, filename.c_str(), O_RDONLY | O_CLOEXEC | O_NOFOLLOW);
    if (fd < 0)
        throw std::runtime_error("Frame disappeared; reconnect after simulator restart");
    try
    {
        struct stat info{};
        if (::fstat(fd, &info) != 0 || !S_ISREG(info.st_mode) || info.st_size != static_cast<off_t>(bytes))
            throw std::runtime_error("Frame file size/type mismatch");
        rgb.create(height, width, CV_MAKETYPE(CV_8U, channels));
        readAll(fd, rgb.data, bytes);
    }
    catch (...)
    {
        ::close(fd);
        throw;
    }
    ::close(fd);

    Frame result;
    if (channels == 3)
        result.rgb = std::move(rgb); // 已是独立存储的 RGB8
    else
        cv::cvtColor(rgb, result.rgb, cv::COLOR_RGBA2RGB);

    std::lock_guard<std::mutex> guard(m.mutex);
    if (m.request != request)
        return std::nullopt; // 读图期间会话变了，这帧作废
    m.request.clear();       // 已拥有独立 RGB 存储，这才算确认上一帧
    result.sample = parseSample(frame, m.generation);
    return result;
}

} // namespace sim_plugin::link
