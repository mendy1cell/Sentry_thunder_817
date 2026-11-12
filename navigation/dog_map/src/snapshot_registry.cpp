#include "dog_map/snapshot_registry.hpp"

#include <utility>

namespace dog_map
{
SnapshotRegistry & SnapshotRegistry::instance()
{
  static SnapshotRegistry registry;
  return registry;
}

uint64_t SnapshotRegistry::publish(std::shared_ptr<OccSnapshot> snapshot)
{
  if (!snapshot) {
    snapshot = std::make_shared<OccSnapshot>();
  }
  std::lock_guard<std::mutex> lock(mutex_);
  snapshot->version = ++version_;
  latest_ = std::move(snapshot);
  return version_;
}

std::shared_ptr<const OccSnapshot> SnapshotRegistry::latest() const
{
  std::lock_guard<std::mutex> lock(mutex_);
  return latest_;
}
}  // namespace dog_map
