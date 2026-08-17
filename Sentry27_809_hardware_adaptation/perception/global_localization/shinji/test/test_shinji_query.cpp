#include <gtest/gtest.h>

#include <rclcpp/rclcpp.hpp>
#include <std_srvs/srv/empty.hpp>
#include <sensor_msgs/msg/point_cloud2.hpp>
#include <pcl_conversions/pcl_conversions.h>
#include <rcutils/logging.h>

#include <shinji/shinji.hpp>
#include <shinji/shinji_node.hpp>

#include <array>
#include <atomic>
#include <chrono>
#include <cstdarg>
#include <cstdio>
#include <cstdlib>
#include <filesystem>
#include <fstream>
#include <memory>
#include <string>
#include <thread>
#include <vector>

namespace fs = std::filesystem;

namespace {

// Activate the deterministic in-flight delay hook (see include/shinji/
// shinji.hpp): every query holds query_mutex for at least this long once
// started, so "query provably in flight" is a counter poll, not timing luck.
// Runs during static initialization, before any test executes.
constexpr int kQueryDelayMs = 250;
[[maybe_unused]] const bool kDelayEnvInstalled = [] {
  ::setenv("SHINJI_TEST_QUERY_DELAY_MS", std::to_string(kQueryDelayMs).c_str(), 1);
  return true;
}();

using namespace std::chrono_literals;

constexpr auto kSpinTimeout = std::chrono::seconds(30);
constexpr auto kShortTimeout = std::chrono::seconds(10);

// Small deterministic synthetic corridor grid (21 x 3 points at z = 0.5).
std::vector<std::array<float, 3>> syntheticPoints() {
  std::vector<std::array<float, 3>> points;
  for (int x = 0; x <= 20; ++x) {
    for (int y = 0; y <= 2; ++y) {
      points.push_back({x * 0.1f, y * 0.1f, 0.5f});
    }
  }
  return points;
}

void writeXyzPcd(const fs::path& path, const std::vector<std::array<float, 3>>& points) {
  std::ofstream out(path);
  out << "# .PCD v0.7 - Point Cloud Data file format\n"
      << "VERSION 0.7\nFIELDS x y z\nSIZE 4 4 4\nTYPE F F F\nCOUNT 1 1 1\n"
      << "WIDTH " << points.size() << "\nHEIGHT 1\nVIEWPOINT 0 0 0 1 0 0 0\n"
      << "POINTS " << points.size() << "\nDATA ascii\n";
  for (const auto& p : points) {
    out << p[0] << " " << p[1] << " " << p[2] << "\n";
  }
}

// FPFHSignature33 is a single 33-float histogram field named fpfh_histogram.
// Values are irrelevant with TEASER disabled; the map loader only requires a
// non-empty, loadable features cloud of the same size as the filtered map.
void writeFpfhPcd(const fs::path& path, size_t count) {
  std::ofstream out(path);
  out << "# .PCD v0.7 - Point Cloud Data file format\n"
      << "VERSION 0.7\nFIELDS fpfh_histogram\nSIZE 4\nTYPE F\nCOUNT 33\n"
      << "WIDTH " << count << "\nHEIGHT 1\nVIEWPOINT 0 0 0 1 0 0 0\n"
      << "POINTS " << count << "\nDATA ascii\n";
  for (size_t i = 0; i < count; ++i) {
    for (int f = 0; f < 33; ++f) {
      out << (f == 0 ? "0" : " 0");
    }
    out << "\n";
  }
}

// Test fixture directory: prior map (origin/filtered/features) + config json.
fs::path makeFixture(const std::string& tag) {
  const auto root = fs::temp_directory_path() /
                    ("shinji_query_test_" + tag + "_" + std::to_string(::getpid()));
  fs::remove_all(root);
  const auto map_dir = root / "map";
  fs::create_directories(map_dir);

  const auto points = syntheticPoints();
  writeXyzPcd(map_dir / "globalmap_origin.pcd", points);
  writeXyzPcd(map_dir / "globalmap_filtered.pcd", points);
  writeFpfhPcd(map_dir / "globalmap_features.pcd", points.size());

  const std::string map_dir_str = map_dir.string();
  const std::string config = R"json({
  "ros": {
    "cloud_topic": "/shinji_query_test/cloud_registered",
    "globalmap_frame": "map",
    "lidar_odom_frame": "odom",
    "lidar_base_frame": "base_link",
    "publish_map2odom_tf": false,
    "tf_listen_timeout": 0.1
  },
  "common": {
    "circular_buffer_capacity": 8,
    "transformation_needed": false,
    "globalmap_directory": ")json" + map_dir_str + R"json(",
    "globalmap_origin": "globalmap_origin.pcd",
    "globalmap_filtered": "globalmap_filtered.pcd",
    "globalmap_features": "globalmap_features.pcd",
    "centered": false,
    "centroid": [0.0, 0.0, 0.0]
  },
  "logging": {
    "enable": false,
    "pcd_saving_path": "",
    "console_output": false,
    "console_level": "info",
    "file_output": false,
    "logging_dir": "",
    "logging_level": "info",
    "rotate_logs": false,
    "max_file_size_kb": 8192,
    "max_files": 10
  },
  "fpfh": {"normal_estimation_radius": 0.5, "search_radius": 1.0, "num_threads": 1},
  "gicp": {
    "enable": true,
    "source_frames": 2,
    "voxel_resolution": 0.05,
    "inlier_fraction_threshold": 0.0,
    "num_threads": 1,
    "num_neighbors": 5,
    "variance": 0.25
  },
  "teaser": {
    "enable": false,
    "source_frames": 1,
    "voxel_resolution": 0.4,
    "max_correspondence_distance": 0.5,
    "inlier_fraction_threshold": 0.4,
    "cross_check": true,
    "tuple_test": false,
    "tuple_scale": 0.95,
    "noise_bound": 0.3,
    "cbar2": 1.0,
    "rotation_max_iterations": 10,
    "rotation_gnc_factor": 1.2,
    "rotation_cost_threshold": 0.005,
    "cost_estimation_method": "Flann"
  },
  "cropbox": {
    "enable": false,
    "negative": false,
    "min_x": 0.0, "max_x": 0.0,
    "min_y": 0.0, "max_y": 0.0,
    "min_z": 0.0, "max_z": 0.0
  },
  "initial_guess": {
    "enable": false,
    "voxel_resolution": 0.8,
    "inlier_fraction_threshold": 0.5,
    "translation": [0.0, 0.0, 0.0],
    "rotation": [0.0, 0.0, 0.0, 1.0]
  },
  "static_extractor": {"enable": false, "min_frame_count": 2, "voxel_resolution": 0.15}
}
)json";
  const auto config_path = root / "config.json";
  { std::ofstream out(config_path); out << config; }
  return config_path;
}

pcl::PointCloud<shinji::PointT>::Ptr frameCloud() {
  auto cloud = std::make_shared<pcl::PointCloud<shinji::PointT>>();
  for (const auto& p : syntheticPoints()) {
    shinji::PointT pt;
    pt.x = p[0];
    pt.y = p[1];
    pt.z = p[2];
    pt.intensity = 0.0f;
    cloud->push_back(pt);
  }
  cloud->width = static_cast<uint32_t>(cloud->size());
  cloud->height = 1;
  cloud->is_dense = true;
  return cloud;
}

void insertFrames(shinji::Shinji& core, int count = 3) {
  const auto cloud = frameCloud();
  for (int i = 0; i < count; ++i) {
    core.insert_frame(Eigen::Isometry3d::Identity(), cloud);
  }
}

// Bounded poll for a predicate on an atomic: synchronization by observation,
// not by sleep duration.
bool waitFor(const std::atomic<int>& counter, int expected, std::chrono::milliseconds timeout) {
  const auto deadline = std::chrono::steady_clock::now() + timeout;
  while (std::chrono::steady_clock::now() < deadline) {
    if (counter.load() >= expected) {
      return true;
    }
    std::this_thread::sleep_for(1ms);
  }
  return counter.load() >= expected;
}

template <typename Predicate>
bool spinUntil(rclcpp::executors::SingleThreadedExecutor& executor, Predicate predicate,
               std::chrono::milliseconds timeout) {
  const auto deadline = std::chrono::steady_clock::now() + timeout;
  while (std::chrono::steady_clock::now() < deadline) {
    executor.spin_some();
    if (predicate()) {
      return true;
    }
    std::this_thread::sleep_for(1ms);
  }
  executor.spin_some();
  return predicate();
}

std::atomic<int> g_busy_drop_logs{0};

void busyDropCountingHandler(const rcutils_log_location_t*, int, const char*,
                             rcutils_time_point_value_t, const char* format, va_list* args) {
  char buffer[512];
  if (::vsnprintf(buffer, sizeof(buffer), format, *args) < 0) {
    return;
  }
  if (std::string(buffer).find("Another alignment is running") != std::string::npos) {
    g_busy_drop_logs.fetch_add(1, std::memory_order_relaxed);
  }
}

}  // namespace

// Two sequential service-style requests must each complete a query.
// This is the regression test for the double try_lock on the non-recursive
// query_mutex: on the broken code, try_request() acquires the mutex and then
// query() fails its inner try_lock, so EVERY request (including an idle one)
// returns TRY_LOCK_FAILED and no /shinji/result is ever published.
TEST(ShinjiQuery, TryRequestTwiceSequentiallyBothSucceed) {
  const auto config_path = makeFixture("sequential");
  shinji::Shinji core;
  core.initialize(config_path.string());

  insertFrames(core, 3);

  const auto first = core.try_request();
  ASSERT_TRUE(first.ok) << "first query dropped: error=" << static_cast<int>(first.error)
                        << " message=" << first.message;

  // query_locked() consumes the source frames; re-insert before request two.
  insertFrames(core, 2);

  const auto second = core.try_request();
  ASSERT_TRUE(second.ok) << "second query dropped: error=" << static_cast<int>(second.error)
                         << " message=" << second.message;
}

// Core busy-drop: a request issued while another query provably holds
// query_mutex (test_queries_started advanced, test_queries_finished has not)
// must return TRY_LOCK_FAILED, and exactly one query must run.
TEST(ShinjiQuery, SecondRequestWhileQueryRunningIsDropped) {
  const auto config_path = makeFixture("busy_core");
  shinji::Shinji core;
  core.initialize(config_path.string());
  insertFrames(core, 3);

  std::thread runner([&] { (void)core.try_request(); });

  ASSERT_TRUE(waitFor(core.test_queries_started, 1, kShortTimeout));
  EXPECT_EQ(0, core.test_queries_finished.load());

  const auto dropped = core.try_request();
  EXPECT_FALSE(dropped.ok);
  EXPECT_EQ(shinji::ErrorCode::TRY_LOCK_FAILED, dropped.error);

  runner.join();
  ASSERT_TRUE(waitFor(core.test_queries_finished, 1, kShortTimeout));
  EXPECT_EQ(1, core.test_queries_started.load());

  // Recovery: the next request after drain is accepted, not deadlocked.
  insertFrames(core, 2);
  const auto recovered = core.try_request();
  ASSERT_TRUE(recovered.ok) << "post-busy query dropped: error="
                            << static_cast<int>(recovered.error);
}

// Burst adversarial: many requests arriving while one query runs are all
// dropped, nothing deadlocks, and the pipeline still accepts work afterwards.
TEST(ShinjiQuery, BurstRequestsWhileQueryRunningAreAllDropped) {
  const auto config_path = makeFixture("burst_core");
  shinji::Shinji core;
  core.initialize(config_path.string());
  insertFrames(core, 3);

  std::thread runner([&] { (void)core.try_request(); });
  ASSERT_TRUE(waitFor(core.test_queries_started, 1, kShortTimeout));

  constexpr int kBurst = 5;
  std::vector<std::thread> burst;
  for (int i = 0; i < kBurst; ++i) {
    burst.emplace_back([&] {
      const auto result = core.try_request();
      EXPECT_FALSE(result.ok);
      EXPECT_EQ(shinji::ErrorCode::TRY_LOCK_FAILED, result.error);
    });
  }
  for (auto& thread : burst) {
    thread.join();
  }
  runner.join();

  ASSERT_TRUE(waitFor(core.test_queries_finished, 1, kShortTimeout));
  EXPECT_EQ(1, core.test_queries_started.load());

  insertFrames(core, 2);
  const auto recovered = core.try_request();
  ASSERT_TRUE(recovered.ok);
}

class ShinjiNodeQueryTest : public ::testing::Test {
protected:
  static void SetUpTestSuite() {
    // Pin a unique domain so this node-creating gtest cannot collide with the
    // ROS graph of another worker/package on the shared default domain.
    ::setenv("ROS_DOMAIN_ID", "71", 1);
    if (!rclcpp::ok()) {
      rclcpp::init(0, nullptr);
    }
  }

  static void TearDownTestSuite() { rclcpp::shutdown(); }

  struct Harness {
    rclcpp::Node::SharedPtr helper;
    std::shared_ptr<shinji::ShinjiNode> node;
    rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr cloud_pub;
    rclcpp::Client<std_srvs::srv::Empty>::SharedPtr client;
    std::vector<rclcpp::Client<std_srvs::srv::Empty>::FutureAndRequestId> futures;

    explicit Harness(const fs::path& config_path, const std::string& tag)
        : helper(std::make_shared<rclcpp::Node>(
            "shinji_query_helper_" + tag, rclcpp::NodeOptions().use_intra_process_comms(true))) {
      cloud_pub = helper->create_publisher<sensor_msgs::msg::PointCloud2>(
        "/shinji_query_test/cloud_registered", rclcpp::SensorDataQoS());
      client = helper->create_client<std_srvs::srv::Empty>("/shinji/query");

      // Same-process nodes default to DDS, whose discovery is unreliable under
      // load. Intra-process comm routes the cloud topic through the in-process
      // manager (no DDS discovery race) so frame insertion is deterministic.
      // Services stay on DDS.
      node = std::make_shared<shinji::ShinjiNode>(rclcpp::NodeOptions()
        .parameter_overrides({rclcpp::Parameter("config_file", config_path.string())})
        .use_intra_process_comms(true));
    }

    void publishClouds(int count) {
      sensor_msgs::msg::PointCloud2 msg;
      pcl::toROSMsg(*frameCloud(), msg);
      msg.header.frame_id = "base_link";
      for (int i = 0; i < count; ++i) {
        msg.header.stamp = helper->now();
        cloud_pub->publish(msg);
      }
    }

    // Empty responses always report success; tests must assert on the core's
    // query-completion counters, never on the response alone.
    void requestRelocalize() {
      futures.push_back(client->async_send_request(std::make_shared<std_srvs::srv::Empty::Request>()));
    }
  };
};

// Happy QA scenario at node level: two sequential /shinji/query service calls
// each complete a query. Assert on the core's query-completion counters, NOT on
// the always-successful Empty responses (the /shinji/result publication itself
// is the runtime smoke's observable, covered by the orchestrator QA lane).
TEST_F(ShinjiNodeQueryTest, ServiceTwiceSequentiallyCompletesTwoQueries) {
  Harness harness(makeFixture("node_seq"), "seq");
  rclcpp::executors::SingleThreadedExecutor executor;
  executor.add_node(harness.helper);
  executor.add_node(harness.node);

  ASSERT_TRUE(spinUntil(executor, [&] { return harness.client->service_is_ready(); },
                        kShortTimeout))
      << "service did not become ready";

  harness.publishClouds(3);
  ASSERT_TRUE(spinUntil(
    executor, [&] { return harness.node->test_core().test_frames_inserted.load() >= 3; },
    kShortTimeout))
      << "no source frames inserted";

  harness.requestRelocalize();
  ASSERT_TRUE(spinUntil(
    executor, [&] { return harness.node->test_core().test_queries_finished.load() >= 1; },
    kSpinTimeout))
      << "first query did not complete";

  harness.publishClouds(3);
  ASSERT_TRUE(spinUntil(
    executor, [&] { return harness.node->test_core().test_frames_inserted.load() >= 6; },
    kShortTimeout))
      << "no source frames re-inserted";

  harness.requestRelocalize();
  ASSERT_TRUE(spinUntil(
    executor, [&] { return harness.node->test_core().test_queries_finished.load() >= 2; },
    kSpinTimeout))
      << "second query did not complete";

  EXPECT_EQ(2, harness.node->test_core().test_queries_started.load());
}

// Failure QA scenario at node level: requests issued while a query is provably
// running are dropped with the "Another alignment is running" log, exactly one
// completion occurs, and the next request after drain still completes (no
// deadlock under burst).
TEST_F(ShinjiNodeQueryTest, RequestDuringRunningQueryIsDroppedWithLog) {
  rcutils_logging_set_output_handler(busyDropCountingHandler);
  g_busy_drop_logs.store(0);

  Harness harness(makeFixture("node_busy"), "busy");
  rclcpp::executors::SingleThreadedExecutor executor;
  executor.add_node(harness.helper);
  executor.add_node(harness.node);

  ASSERT_TRUE(spinUntil(executor, [&] { return harness.client->service_is_ready(); },
                        kShortTimeout));

  harness.publishClouds(3);
  ASSERT_TRUE(spinUntil(
    executor, [&] { return harness.node->test_core().test_frames_inserted.load() >= 3; },
    kShortTimeout));

  harness.requestRelocalize();
  // Deterministic in-flight gate: the query now holds query_mutex for the
  // configured delay; finished has not advanced yet.
  ASSERT_TRUE(spinUntil(
    executor, [&] { return harness.node->test_core().test_queries_started.load() >= 1; },
    kShortTimeout));
  ASSERT_EQ(0, harness.node->test_core().test_queries_finished.load());

  constexpr int kBurst = 3;
  for (int i = 0; i < kBurst; ++i) {
    harness.requestRelocalize();
  }
  ASSERT_TRUE(spinUntil(executor, [&] { return g_busy_drop_logs.load() >= kBurst; },
                        kShortTimeout))
      << "burst requests were not visibly dropped with the busy log";

  ASSERT_TRUE(spinUntil(
    executor, [&] { return harness.node->test_core().test_queries_finished.load() >= 1; },
    kSpinTimeout));
  EXPECT_EQ(1, harness.node->test_core().test_queries_started.load());

  // Recovery after the burst: exactly one more completed query (no deadlock).
  harness.publishClouds(3);
  ASSERT_TRUE(spinUntil(
    executor, [&] { return harness.node->test_core().test_frames_inserted.load() >= 6; },
    kShortTimeout));
  harness.requestRelocalize();
  ASSERT_TRUE(spinUntil(
    executor, [&] { return harness.node->test_core().test_queries_finished.load() >= 2; },
    kSpinTimeout));
  EXPECT_EQ(2, harness.node->test_core().test_queries_started.load());

  rcutils_logging_set_output_handler(rcutils_logging_console_output_handler);
}

// Destroy-in-flight: destroy the node while a query is provably running
// (test_queries_started == 1, holding query_mutex). ~ShinjiNode must join the
// worker before member teardown. Non-vacuous WITHOUT TSAN via the deterministic
// delay hook: the query sleeps kQueryDelayMs while holding query_mutex, so the
// destructor MUST block for ~kQueryDelayMs to join it; a destructor that does
// not join (the old detached-thread bug) returns almost immediately.
TEST_F(ShinjiNodeQueryTest, DestroyNodeWhileQueryInFlightJoinsCleanly) {
  Harness harness(makeFixture("node_destroy"), "destroy");
  rclcpp::executors::SingleThreadedExecutor executor;
  executor.add_node(harness.helper);
  executor.add_node(harness.node);

  ASSERT_TRUE(spinUntil(executor, [&] { return harness.client->service_is_ready(); },
                        kShortTimeout));

  harness.publishClouds(3);
  ASSERT_TRUE(spinUntil(
    executor, [&] { return harness.node->test_core().test_frames_inserted.load() >= 3; },
    kShortTimeout));

  harness.requestRelocalize();
  ASSERT_TRUE(spinUntil(
    executor, [&] { return harness.node->test_core().test_queries_started.load() >= 1; },
    kShortTimeout));
  ASSERT_EQ(0, harness.node->test_core().test_queries_finished.load());

  // The query now sleeps kQueryDelayMs while holding query_mutex. Destroy the
  // node mid-query: a joining destructor blocks until the query completes
  // (~kQueryDelayMs); a non-joining destructor returns almost immediately.
  const auto in_flight_at = std::chrono::steady_clock::now();
  executor.remove_node(harness.node);
  harness.node.reset();
  const auto destructor_ms =
    std::chrono::duration_cast<std::chrono::milliseconds>(
      std::chrono::steady_clock::now() - in_flight_at).count();

  ASSERT_GE(destructor_ms, kQueryDelayMs * 3 / 4)
    << "destructor returned after " << destructor_ms
    << " ms; a joining destructor must block for the in-flight query (~"
    << kQueryDelayMs << " ms)";
}
