#pragma once

#include <array>
#include <cstddef>
#include <cstdint>
#include <filesystem>
#include <memory>
#include <string>
#include <vector>

namespace tracker_manager
{

struct EstimatorRecordConfig
{
    bool enabled = false;
    std::filesystem::path path;
    std::uint64_t max_total_bytes = 50ULL * 1024ULL * 1024ULL * 1024ULL;
    std::uint64_t segment_bytes = 1ULL * 1024ULL * 1024ULL * 1024ULL;
    std::uint64_t min_free_bytes = 5ULL * 1024ULL * 1024ULL * 1024ULL;
    std::size_t queue_size = 4096;
};

// A compact, versioned record containing the filter input/output needed for
// offline estimator training. The recorder is deliberately independent of
// Eigen and ROS so the MCAP payload stays stable across build configurations.
struct EstimatorRecord
{
    std::uint64_t timestamp_ns = 0;
    float dt = 0.0F;
    std::array<float, 4> measurement{};
    std::array<float, 12> posterior_state{};
    float nis = 0.0F;
    float distance = 0.0F;
    float reprojection_error = 0.0F;
    std::uint8_t tracking = 0;
    std::uint8_t tracker_state = 0;
    std::uint8_t armor_jump = 0;
    std::uint8_t measurement_valid = 0;
};

class EstimatorRecorder
{
public:
    explicit EstimatorRecorder(EstimatorRecordConfig config);
    ~EstimatorRecorder();

    EstimatorRecorder(const EstimatorRecorder &) = delete;
    EstimatorRecorder &operator=(const EstimatorRecorder &) = delete;

    // Non-blocking from the caller's perspective. Returns false when disabled,
    // stopped by a limit, or when the bounded queue is full.
    bool push(const EstimatorRecord &record);
    void close();
    [[nodiscard]] bool active() const;
    [[nodiscard]] std::uint64_t dropped() const;

private:
    class Impl;
    std::unique_ptr<Impl> impl_;
};

// Stable little-endian payload used by the MCAP topic. The schema version is
// included as the first uint16 so replay tools can reject incompatible data.
std::vector<std::byte> serializeEstimatorRecord(const EstimatorRecord &record);

}  // namespace tracker_manager
