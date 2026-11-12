#include <gtest/gtest.h>

#include <atomic>
#include <chrono>
#include <thread>
#include <vector>

#include "dog_map/publish_policy.hpp"
#include "dog_map/snapshot_registry.hpp"

using dog_map::OccSnapshot;
using dog_map::SnapshotRegistry;

namespace
{
std::shared_ptr<OccSnapshot> makeSnap(int64_t stamp, size_t n)
{
  auto s = std::make_shared<OccSnapshot>();
  s->stamp_ns = stamp;
  s->points.assign(n, dog_map::Point2f{1.f, 2.f});
  return s;
}
}  // namespace

TEST(SnapshotRegistry, PublishLatestAndVersion)
{
  auto & reg = SnapshotRegistry::instance();
  const uint64_t v1 = reg.publish(makeSnap(10, 3));
  auto a = reg.latest();
  ASSERT_TRUE(a);
  EXPECT_EQ(a->version, v1);
  EXPECT_EQ(a->stamp_ns, 10);
  EXPECT_EQ(a->points.size(), 3u);
  EXPECT_EQ(a->frame_id, "map");

  // Empty snapshots are published too and still bump the version.
  const uint64_t v2 = reg.publish(makeSnap(20, 0));
  EXPECT_EQ(v2, v1 + 1);
  auto b = reg.latest();
  EXPECT_EQ(b->version, v2);
  EXPECT_TRUE(b->points.empty());
  // Old readers keep their snapshot alive and unchanged.
  EXPECT_EQ(a->points.size(), 3u);
  EXPECT_EQ(a->version, v1);
}

TEST(SnapshotRegistry, SingleInstance)
{
  EXPECT_EQ(&SnapshotRegistry::instance(), &SnapshotRegistry::instance());
}

TEST(SnapshotRegistry, ConcurrentReadersWriter)
{
  auto & reg = SnapshotRegistry::instance();
  std::atomic<bool> stop{false};
  std::atomic<int> bad{0};
  const uint64_t baseline = reg.publish(makeSnap(0, 0));  // earlier tests used the singleton
  std::vector<std::thread> readers;
  for (int i = 0; i < 4; ++i) {
    readers.emplace_back([&] {
      uint64_t last = 0;
      while (!stop) {
        auto s = reg.latest();
        if (!s || s->version <= baseline) continue;
        // snapshot is internally consistent: stamp == points.size() by construction
        if (static_cast<size_t>(s->stamp_ns) != s->points.size()) ++bad;
        if (s->version < last) ++bad;  // never goes backwards
        last = s->version;
      }
    });
  }
  std::thread writer([&] {
    const auto end = std::chrono::steady_clock::now() + std::chrono::milliseconds(300);
    size_t n = 0;
    while (std::chrono::steady_clock::now() < end) {
      n = (n + 1) % 200;
      reg.publish(makeSnap(static_cast<int64_t>(n), n));
    }
    stop = true;
  });
  writer.join();
  for (auto & t : readers) t.join();
  EXPECT_EQ(bad.load(), 0);
}

TEST(PublishPolicy, InfOccDecision)
{
  using dog_map::shouldPublishInfOcc;
  EXPECT_TRUE(shouldPublishInfOcc(false, 0));  // topic mode: always
  EXPECT_TRUE(shouldPublishInfOcc(false, 3));
  EXPECT_FALSE(shouldPublishInfOcc(true, 0));  // shared mode: only with listeners
  EXPECT_TRUE(shouldPublishInfOcc(true, 1));
}
