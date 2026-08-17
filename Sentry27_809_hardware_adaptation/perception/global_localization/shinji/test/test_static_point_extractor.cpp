#include <gtest/gtest.h>

#include <shinji/static_point_extractor.hpp>
#include <array>
#include <vector>

namespace {

pcl::PointCloud<shinji::PointT>::Ptr makeCloud(std::initializer_list<std::array<float, 3>> pts) {
  auto cloud = std::make_shared<pcl::PointCloud<shinji::PointT>>();
  for (const auto& p : pts) {
    shinji::PointT pt;
    pt.x = p[0];
    pt.y = p[1];
    pt.z = p[2];
    cloud->push_back(pt);
  }
  cloud->width = static_cast<uint32_t>(cloud->size());
  cloud->height = 1;
  cloud->is_dense = true;
  return cloud;
}

shinji::AlignFrame makeFrame(const pcl::PointCloud<shinji::PointT>::Ptr& cloud,
                             const Eigen::Vector3d& translation = Eigen::Vector3d::Zero()) {
  Eigen::Isometry3d pose = Eigen::Isometry3d::Identity();
  pose.translation() = translation;
  return shinji::AlignFrame(pose, cloud);
}

shinji::StaticExtractorConfig makeConfig(int min_frame_count, double resolution) {
  return shinji::StaticExtractorConfig{true, min_frame_count, resolution};
}

}  // namespace

TEST(StaticPointExtractor, AllStaticPointsPreserved) {
  shinji::StaticPointExtractor extractor(makeConfig(3, 0.1));

  auto cloud = makeCloud({{1.0, 2.0, 0.5}, {3.0, 1.0, 0.5}, {2.0, 3.0, 1.0}});

  std::vector<shinji::AlignFrame> frames;
  for (int i = 0; i < 5; i++) {
    frames.push_back(makeFrame(cloud));
  }

  auto result = extractor.extract(frames);
  ASSERT_TRUE(result != nullptr);
  EXPECT_EQ(result->size(), 3u);
}

TEST(StaticPointExtractor, AllDynamicPointsRemoved) {
  shinji::StaticPointExtractor extractor(makeConfig(4, 0.1));

  std::vector<shinji::AlignFrame> frames;
  for (int i = 0; i < 5; i++) {
    auto cloud = makeCloud({{static_cast<float>(i) * 0.5f, 0.0f, 0.0f}});
    frames.push_back(makeFrame(cloud));
  }

  auto result = extractor.extract(frames);
  ASSERT_TRUE(result != nullptr);
  EXPECT_EQ(result->size(), 0u);
}

TEST(StaticPointExtractor, MixedStaticDynamic) {
  shinji::StaticPointExtractor extractor(makeConfig(4, 0.1));

  std::vector<shinji::AlignFrame> frames;
  for (int i = 0; i < 5; i++) {
    auto cloud = makeCloud({
      {1.0f, 1.0f, 0.5f},
      {static_cast<float>(i) * 0.5f, 0.0f, 0.0f}
    });
    frames.push_back(makeFrame(cloud));
  }

  auto result = extractor.extract(frames);
  ASSERT_TRUE(result != nullptr);
  EXPECT_EQ(result->size(), 1u);
  EXPECT_NEAR(result->points[0].x, 1.0, 0.02);
  EXPECT_NEAR(result->points[0].y, 1.0, 0.02);
  EXPECT_NEAR(result->points[0].z, 0.5, 0.02);
}

TEST(StaticPointExtractor, EmptyInput) {
  shinji::StaticPointExtractor extractor(makeConfig(3, 0.1));

  std::vector<shinji::AlignFrame> frames;
  auto result = extractor.extract(frames);
  ASSERT_TRUE(result != nullptr);
  EXPECT_EQ(result->size(), 0u);
}

TEST(StaticPointExtractor, SingleFrameWithHighThreshold) {
  shinji::StaticPointExtractor extractor(makeConfig(3, 0.1));

  auto cloud = makeCloud({{1.0, 2.0, 0.5}});
  std::vector<shinji::AlignFrame> frames = {makeFrame(cloud)};

  auto result = extractor.extract(frames);
  ASSERT_TRUE(result != nullptr);
  EXPECT_EQ(result->size(), 0u);
}

TEST(StaticPointExtractor, SingleFrameWithLowThreshold) {
  shinji::StaticPointExtractor extractor(makeConfig(1, 0.1));

  auto cloud = makeCloud({{1.0, 2.0, 0.5}, {3.0, 1.0, 0.5}});
  std::vector<shinji::AlignFrame> frames = {makeFrame(cloud)};

  auto result = extractor.extract(frames);
  ASSERT_TRUE(result != nullptr);
  EXPECT_EQ(result->size(), 2u);
}

TEST(StaticPointExtractor, CoordinateUnificationWithRobotMotion) {
  shinji::StaticPointExtractor extractor(makeConfig(3, 0.1));

  std::vector<shinji::AlignFrame> frames;
  for (int i = 0; i < 5; i++) {
    Eigen::Vector3d robot_pos(0.1 * i, 0.0, 0.0);
    float local_x = 5.0f - 0.1f * i;
    auto cloud = makeCloud({{local_x, 0.0f, 0.5f}});
    frames.push_back(makeFrame(cloud, robot_pos));
  }

  auto result = extractor.extract(frames);
  ASSERT_TRUE(result != nullptr);
  ASSERT_EQ(result->size(), 1u);
  EXPECT_NEAR(result->points[0].x, 5.0, 0.05);
  EXPECT_NEAR(result->points[0].y, 0.0, 0.05);
  EXPECT_NEAR(result->points[0].z, 0.5, 0.05);
}

TEST(StaticPointExtractor, VoxelResolutionAffectsMerging) {
  shinji::StaticPointExtractor extractor(makeConfig(3, 0.5));

  std::vector<shinji::AlignFrame> frames;
  for (int i = 0; i < 5; i++) {
    auto cloud = makeCloud({{1.00f, 1.0f, 0.5f}, {1.15f, 1.0f, 0.5f}});
    frames.push_back(makeFrame(cloud));
  }

  auto result = extractor.extract(frames);
  ASSERT_TRUE(result != nullptr);
  EXPECT_EQ(result->size(), 1u);
}
