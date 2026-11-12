#include "tracker_manager/estimator_recorder.hpp"

#include <atomic>
#include <condition_variable>
#include <deque>
#include <fstream>
#include <limits>
#include <mutex>
#include <thread>
#include <vector>
#include <chrono>
#include <system_error>
#if defined(__linux__)
#include <unistd.h>
#endif

#include "rosbag_io/rosbag_types.hpp"
#include "rosbag_io/writer.hpp"

namespace tracker_manager
{
namespace
{
constexpr std::uint16_t kSchemaVersion = 1;
// MCAP writes index/footer data when a segment is closed. Keep a generous
// reserve out of each configured segment so the on-disk file remains below
// its limit even though Writer buffers compressed chunks internally.
constexpr std::uint64_t kFileOverheadReserve = 16ULL * 1024ULL * 1024ULL;
constexpr char kTopic[] = "/autoaim/estimator/frame";
constexpr char kType[] = "autoaim/EstimatorRecord";
constexpr char kSchema[] =
    "uint16 schema_version\nuint64 timestamp_ns\nfloat32 dt\n"
    "float32 measurement[4]\nfloat32 posterior_state[12]\n"
    "float32 nis\nfloat32 distance\nfloat32 reprojection_error\n"
    "uint8 tracking\nuint8 tracker_state\nuint8 armor_jump\nuint8 measurement_valid\n";

template <typename T>
void append(std::vector<std::byte> &out, T value)
{
    const auto *p = reinterpret_cast<const std::byte *>(&value);
    out.insert(out.end(), p, p + sizeof(T));
}

std::uint64_t directoryBytes(const std::filesystem::path &dir)
{
    std::uint64_t total = 0;
    std::error_code ec;
    if (!std::filesystem::exists(dir, ec))
        return 0;
    for (const auto &entry : std::filesystem::directory_iterator(dir, ec))
    {
        if (ec)
            break;
        if (entry.is_regular_file(ec) && entry.path().extension() == ".mcap")
        {
            const auto size = entry.file_size(ec);
            if (!ec && size <= std::numeric_limits<std::uint64_t>::max() - total)
                total += size;
        }
    }
    return total;
}

std::uint64_t freeBytes(const std::filesystem::path &path)
{
    std::error_code ec;
    const auto space = std::filesystem::space(path, ec);
    return ec ? 0 : space.available;
}
}  // namespace

std::vector<std::byte> serializeEstimatorRecord(const EstimatorRecord &r)
{
    std::vector<std::byte> out;
    out.reserve(2 + 8 + 4 + 4 * 12 + 4 * 3 + 4);
    append(out, kSchemaVersion);
    append(out, r.timestamp_ns);
    append(out, r.dt);
    for (const float v : r.measurement) append(out, v);
    for (const float v : r.posterior_state) append(out, v);
    append(out, r.nis);
    append(out, r.distance);
    append(out, r.reprojection_error);
    append(out, r.tracking);
    append(out, r.tracker_state);
    append(out, r.armor_jump);
    append(out, r.measurement_valid);
    return out;
}

class EstimatorRecorder::Impl
{
public:
    explicit Impl(EstimatorRecordConfig cfg) : cfg_(std::move(cfg))
    {
        if (!cfg_.enabled || cfg_.path.empty() || cfg_.max_total_bytes == 0 ||
            cfg_.segment_bytes == 0 || cfg_.queue_size == 0)
            return;
        std::error_code ec;
        const auto now = std::chrono::duration_cast<std::chrono::milliseconds>(
            std::chrono::system_clock::now().time_since_epoch()).count();
#if defined(__linux__)
        const auto pid = static_cast<unsigned long>(::getpid());
#else
        const auto pid = 0UL;
#endif
        // Every invocation gets its own directory. This makes max_total_gib a
        // true per-recording limit and prevents old sessions from being
        // overwritten or consuming the current session's budget.
        cfg_.path /= "session_" + std::to_string(now) + "_" + std::to_string(pid);
        std::filesystem::create_directories(cfg_.path, ec);
        if (ec || freeBytes(cfg_.path) <= cfg_.min_free_bytes)
            return;
        active_ = true;
        worker_ = std::thread(&Impl::run, this);
    }

    ~Impl() { close(); }

    bool push(const EstimatorRecord &record)
    {
        std::lock_guard lock(mutex_);
        if (!active_ || queue_.size() >= cfg_.queue_size)
        {
            ++dropped_;
            return false;
        }
        queue_.push_back(record);
        cv_.notify_one();
        return true;
    }

    void close()
    {
        {
            std::lock_guard lock(mutex_);
            if (!active_ && !worker_.joinable())
                return;
            stopping_ = true;
            active_ = false;
        }
        cv_.notify_one();
        if (worker_.joinable())
            worker_.join();
    }

    bool active() const { return active_.load(); }
    std::uint64_t dropped() const { return dropped_.load(); }

private:
    void run()
    {
        std::unique_ptr<rosbag_io::Writer> writer;
        std::uint64_t segment_index = 0;
        std::uint64_t total_before = directoryBytes(cfg_.path);
        std::uint64_t segment_start = 0;
        const std::uint64_t segment_payload_limit =
            cfg_.segment_bytes > kFileOverheadReserve
                ? cfg_.segment_bytes - kFileOverheadReserve
                : std::max<std::uint64_t>(1, cfg_.segment_bytes / 2);

        auto openWriter = [&]() -> bool {
            std::filesystem::path path;
            do {
                path = cfg_.path / ("estimator_" + std::to_string(segment_index++) + ".mcap");
            } while (std::filesystem::exists(path));
            try
            {
                writer = std::make_unique<rosbag_io::Writer>(
                    path.string(), rosbag_io::WriterOptions{.format = rosbag_io::BagFormat::Mcap,
                                                             .compression = rosbag_io::Compression::Zstd});
                writer->add_topic(rosbag_io::TopicMetadata{
                    .name = kTopic, .type = kType, .serialization_format = "custom",
                    .schema_encoding = "text", .schema_data = kSchema});
            }
            catch (...)
            {
                writer.reset();
                return false;
            }
            segment_start = 0;
            return true;
        };

        while (true)
        {
            EstimatorRecord record;
            {
                std::unique_lock lock(mutex_);
                cv_.wait(lock, [&] { return stopping_ || !queue_.empty(); });
                if (queue_.empty() && stopping_)
                    break;
                record = queue_.front();
                queue_.pop_front();
            }

            const auto payload = serializeEstimatorRecord(record);
            const auto payload_size = static_cast<std::uint64_t>(payload.size());
            if (!writer)
            {
                if (total_before + payload_size + kFileOverheadReserve >= cfg_.max_total_bytes ||
                    freeBytes(cfg_.path) <= cfg_.min_free_bytes)
                {
                    active_ = false;
                    std::lock_guard lock(mutex_);
                    queue_.clear();
                    break;
                }
                if (!openWriter())
                {
                    active_ = false;
                    std::lock_guard lock(mutex_);
                    queue_.clear();
                    break;
                }
            }
            if (segment_start + payload_size >= segment_payload_limit)
            {
                try { writer->close(); } catch (...) { active_ = false; }
                writer.reset();
                segment_start = 0;
                total_before = directoryBytes(cfg_.path);
                if (!active_)
                    break;
                if (total_before >= cfg_.max_total_bytes ||
                    freeBytes(cfg_.path) <= cfg_.min_free_bytes)
                {
                    active_ = false;
                    std::lock_guard lock(mutex_);
                    queue_.clear();
                    break;
                }
                if (!openWriter())
                {
                    active_ = false;
                    std::lock_guard lock(mutex_);
                    queue_.clear();
                    break;
                }
            }
            if (total_before + payload_size + kFileOverheadReserve >= cfg_.max_total_bytes ||
                freeBytes(cfg_.path) <= cfg_.min_free_bytes)
            {
                if (writer) { try { writer->close(); } catch (...) {} }
                writer.reset();
                active_ = false;
                std::lock_guard lock(mutex_);
                queue_.clear();
                break;
            }
            try
            {
                writer->write(rosbag_io::SerializedMessage{
                    .topic_name = kTopic,
                    .receive_timestamp = record.timestamp_ns,
                    .send_timestamp = record.timestamp_ns,
                    .sequence = sequence_++,
                    .data = payload});
                segment_start += payload_size;
                total_before += payload_size;
            }
            catch (...)
            {
                writer.reset();
                active_ = false;
                std::lock_guard lock(mutex_);
                queue_.clear();
                break;
            }
        }
        if (writer)
        {
            try { writer->close(); } catch (...) {}
        }
    }

    EstimatorRecordConfig cfg_;
    std::deque<EstimatorRecord> queue_;
    mutable std::mutex mutex_;
    std::condition_variable cv_;
    std::thread worker_;
    std::atomic_bool active_{false};
    bool stopping_ = false;
    std::atomic_uint64_t dropped_{0};
    std::uint32_t sequence_ = 0;
};

EstimatorRecorder::EstimatorRecorder(EstimatorRecordConfig config)
    : impl_(std::make_unique<Impl>(std::move(config)))
{
}
EstimatorRecorder::~EstimatorRecorder() = default;
bool EstimatorRecorder::push(const EstimatorRecord &record) { return impl_->push(record); }
void EstimatorRecorder::close() { impl_->close(); }
bool EstimatorRecorder::active() const { return impl_->active(); }
std::uint64_t EstimatorRecorder::dropped() const { return impl_->dropped(); }

}  // namespace tracker_manager
