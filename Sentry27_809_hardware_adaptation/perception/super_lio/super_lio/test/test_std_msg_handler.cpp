// Copyright 2026 HERO Sentry maintainers
// Licensed under the Apache License, Version 2.0

#include <gtest/gtest.h>

#include <cstdint>
#include <deque>

#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/point_cloud2.hpp>
#include <sensor_msgs/point_cloud2_iterator.hpp>

#include "ros/ROSWrapper.h"
#include "common/ds.h"

namespace LI2Sup {

// Matches the friend declaration in ROSWrapper.h; drives the private
// stdMsgHandler and reads the private lidar buffer without a ROS executor.
struct ROSWrapperTestPeer {
  static void handleStdMsg(ROSWrapper& wrapper,
                           const sensor_msgs::msg::PointCloud2::SharedPtr& msg) {
    wrapper.stdMsgHandler(msg);
  }
  static const std::deque<LidarData>& lidarBuffer(const ROSWrapper& wrapper) {
    return wrapper.lidar_buffer_;
  }
  static void clearLidarBuffer(ROSWrapper& wrapper) {
    wrapper.lidar_buffer_.clear();
    wrapper.lidar_pushed_ = false;
    wrapper.last_timestamp_lidar_ = -1.0;
  }
};

} // namespace LI2Sup

namespace {

using LI2Sup::LID_TYPE;
using LI2Sup::LidarData;
using LI2Sup::ROSWrapper;
using LI2Sup::ROSWrapperTestPeer;

void setSensorGlobals(LID_TYPE type) {
  LI2Sup::g_lidar_type = type;
  LI2Sup::g_blind2 = 4.0F;       // blind 2.0 m, squared (matches hero_normalized.yaml)
  LI2Sup::g_maxrange2 = 3600.0F; // maxrange 60.0 m, squared
  LI2Sup::g_filter_rate = 1;     // consider every point (deterministic)
}

sensor_msgs::msg::PointCloud2::SharedPtr makeZeroPointCloud(double stamp_sec) {
  auto msg = std::make_shared<sensor_msgs::msg::PointCloud2>();
  msg->header.frame_id = "lidar_link";
  msg->header.stamp.sec = static_cast<std::int32_t>(stamp_sec);
  msg->header.stamp.nanosec = 0;
  msg->height = 0U;
  msg->width = 0U;
  msg->is_bigendian = false;
  msg->is_dense = true;
  msg->point_step = 16U;
  msg->row_step = 0U;
  sensor_msgs::PointCloud2Modifier modifier(*msg);
  modifier.setPointCloud2FieldsByString(1, "xyz");
  // >= 10 raw bytes (passes the raw-byte guard) but zero points (width == 0).
  msg->data.resize(16U, 0U);
  return msg;
}

sensor_msgs::msg::PointCloud2::SharedPtr makeRingCloud(double stamp_sec,
                                                       double radius,
                                                       std::uint32_t count) {
  auto msg = std::make_shared<sensor_msgs::msg::PointCloud2>();
  msg->header.frame_id = "lidar_link";
  msg->header.stamp.sec = static_cast<std::int32_t>(stamp_sec);
  msg->header.stamp.nanosec = 0;
  msg->height = 1U;
  msg->is_bigendian = false;
  msg->is_dense = true;
  msg->point_step = 16U;
  sensor_msgs::PointCloud2Modifier modifier(*msg);
  modifier.setPointCloud2FieldsByString(1, "xyz");
  msg->width = count;
  modifier.resize(count);
  sensor_msgs::PointCloud2Iterator<float> x(*msg, "x");
  sensor_msgs::PointCloud2Iterator<float> y(*msg, "y");
  sensor_msgs::PointCloud2Iterator<float> z(*msg, "z");
  for (std::uint32_t i = 0U; i < count; ++i, ++x, ++y, ++z) {
    const double angle = 2.0 * M_PI * static_cast<double>(i) / count;
    *x = static_cast<float>(radius * std::cos(angle));
    *y = static_cast<float>(radius * std::sin(angle));
    *z = 0.0F;
  }
  return msg;
}

class StdMsgHandlerTest : public ::testing::Test {
protected:
  void SetUp() override {
    wrapper_ = std::make_shared<ROSWrapper>();
  }

  void TearDown() override {
    wrapper_.reset();
  }

  std::shared_ptr<ROSWrapper> wrapper_;
};

TEST_F(StdMsgHandlerTest, VeloZeroPointCloudDoesNotCrashAndPushesEmptySafeLidarData) {
  setSensorGlobals(LID_TYPE::VELO16);
  ROSWrapperTestPeer::clearLidarBuffer(*wrapper_);
  const double stamp = 100.0;

  auto msg = makeZeroPointCloud(stamp);
  ASSERT_GE(msg->data.size(), 10U);

  ROSWrapperTestPeer::handleStdMsg(*wrapper_, msg);

  const auto& buffer = ROSWrapperTestPeer::lidarBuffer(*wrapper_);
  ASSERT_EQ(buffer.size(), 1U);
  const LidarData& data = buffer.front();
  ASSERT_NE(data.pc, nullptr);
  EXPECT_TRUE(data.pc->empty());
  EXPECT_DOUBLE_EQ(data.start_time, stamp);
  EXPECT_DOUBLE_EQ(data.end_time, stamp);
}

TEST_F(StdMsgHandlerTest, VeloAllBlindFilteredCloudPushesEmptySafeLidarData) {
  setSensorGlobals(LID_TYPE::VELO16);
  ROSWrapperTestPeer::clearLidarBuffer(*wrapper_);
  const double stamp = 200.0;

  // Radius 1.0 m sits unambiguously inside the 2.0 m blind zone, so every
  // point is rejected by validPoint regardless of float rounding.
  auto msg = makeRingCloud(stamp, 1.0, 64U);

  ROSWrapperTestPeer::handleStdMsg(*wrapper_, msg);

  const auto& buffer = ROSWrapperTestPeer::lidarBuffer(*wrapper_);
  ASSERT_EQ(buffer.size(), 1U);
  const LidarData& data = buffer.front();
  ASSERT_NE(data.pc, nullptr);
  EXPECT_TRUE(data.pc->empty());
  EXPECT_DOUBLE_EQ(data.start_time, stamp);
  EXPECT_DOUBLE_EQ(data.end_time, stamp);
}

TEST_F(StdMsgHandlerTest, HesaiZeroPointCloudIsSkipped) {
  setSensorGlobals(LID_TYPE::HESAI16);
  ROSWrapperTestPeer::clearLidarBuffer(*wrapper_);
  const double stamp = 300.0;

  auto msg = makeZeroPointCloud(stamp);
  ASSERT_GE(msg->data.size(), 10U);

  ROSWrapperTestPeer::handleStdMsg(*wrapper_, msg);

  EXPECT_TRUE(ROSWrapperTestPeer::lidarBuffer(*wrapper_).empty());
}

TEST_F(StdMsgHandlerTest, VeloValidRingCloudStillProducesPoints) {
  setSensorGlobals(LID_TYPE::VELO16);
  ROSWrapperTestPeer::clearLidarBuffer(*wrapper_);
  const double stamp = 400.0;

  // Radius strictly inside (blind, maxrange): every point survives.
  auto msg = makeRingCloud(stamp, 5.0, 64U);

  ROSWrapperTestPeer::handleStdMsg(*wrapper_, msg);

  const auto& buffer = ROSWrapperTestPeer::lidarBuffer(*wrapper_);
  ASSERT_EQ(buffer.size(), 1U);
  const LidarData& data = buffer.front();
  ASSERT_NE(data.pc, nullptr);
  EXPECT_EQ(data.pc->size(), 64U);
  EXPECT_DOUBLE_EQ(data.start_time, stamp);
  // PointCloud2 "xyz"-only messages carry no per-point time, so offset_time is
  // 0.0 and end_time collapses to start_time.
  EXPECT_DOUBLE_EQ(data.end_time, stamp);
}

} // namespace

int main(int argc, char** argv) {
  ::testing::InitGoogleTest(&argc, argv);
  rclcpp::init(argc, argv);
  const int result = RUN_ALL_TESTS();
  rclcpp::shutdown();
  return result;
}
