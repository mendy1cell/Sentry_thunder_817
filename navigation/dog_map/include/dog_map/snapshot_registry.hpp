#pragma once
// Process-wide hand-over of the dog_map 2-D occupied set (task 2.2).
// DogMapNode publishes one snapshot per update; in-process readers (fast_layer
// with `source: shared`) copy the shared_ptr and never touch the node.
#include <cstdint>
#include <memory>
#include <mutex>
#include <string>
#include <vector>

namespace dog_map
{
struct Point2f
{
  float x{0.f};
  float y{0.f};
};

struct OccSnapshot
{
  std::string frame_id{"map"};
  int64_t stamp_ns{0};   // node clock at publication
  uint64_t version{0};   // assigned by SnapshotRegistry::publish
  std::vector<Point2f> points;  // occupied cells (may be empty)
};

class SnapshotRegistry
{
public:
  // Exactly one instance per process: the function-local static lives in
  // libdog_map_core.so, which every user links.
  static SnapshotRegistry & instance();

  // Stamps the next version (strictly increasing, starts at 1), then swaps the
  // pointer under the mutex. Returns the assigned version.
  uint64_t publish(std::shared_ptr<OccSnapshot> snapshot);

  // Latest snapshot or nullptr before the first publish.
  std::shared_ptr<const OccSnapshot> latest() const;

private:
  SnapshotRegistry() = default;
  mutable std::mutex mutex_;
  std::shared_ptr<const OccSnapshot> latest_;
  uint64_t version_{0};
};
}  // namespace dog_map
