#include "fast_layer/fast_Layer.hpp"

#include "dog_map/snapshot_registry.hpp"
#include "fast_layer/cloud_age.hpp"

#include <algorithm>
#include <cmath>
#include <limits>
#include <memory>

// #include <nav2_costmap_2d/footprint.hpp>
namespace fast_layer
{
FastLayer::FastLayer() {}
FastLayer::~FastLayer() {}
void FastLayer::onInitialize()
{
  std::string topics_string;

  declareParameter("pointcloud_topic", rclcpp::ParameterValue("pointcloud"));
  declareParameter("cloud_resolution", rclcpp::ParameterValue(0.05));
  declareParameter("max_cloud_age", rclcpp::ParameterValue(0.5));
  declareParameter("source", rclcpp::ParameterValue(std::string("topic")));
  auto node = node_.lock();
  if (!node) {
    throw std::runtime_error{"Failed to lock node"};
  }
  default_value_ = 0;
  rolling_window_ = layered_costmap_->isRolling();
  was_reset_ = false;
  matchSize();
  node->get_parameter(name_ + ".pointcloud_topic", topics_string);
  node->get_parameter(name_ + ".cloud_resolution", cloud_resolution_);
  node->get_parameter(name_ + ".max_cloud_age", max_cloud_age_);
  std::string source = "topic";
  node->get_parameter(name_ + ".source", source);
  clock_ = node->get_clock();
  if (source != "topic" && source != "shared") {
    RCLCPP_WARN(logger_, "fast_layer: unknown source '%s', using 'topic'", source.c_str());
    source = "topic";
  }
  shared_source_ = (source == "shared");
  if (shared_source_) {
    RCLCPP_INFO(logger_, "fast_layer: reading dog_map in-process snapshot (source=shared)");
    return;
  }
  rclcpp::QoS qos(10);
  qos.best_effort();
  pointcloud_sub_ = node->create_subscription<sensor_msgs::msg::PointCloud2>(
    topics_string, qos, std::bind(&FastLayer::pointCloudCallback, this, std::placeholders::_1));
}
void FastLayer::updateBounds(
  double robot_x, double robot_y, double robot_yaw, double * min_x, double * min_y, double * max_x,
  double * max_y)
{
  std::lock_guard<Costmap2D::mutex_t> guard(*getMutex());
  if (rolling_window_)
    updateOrigin(robot_x - getSizeInMetersX() / 2, robot_y - getSizeInMetersY() / 2);

  if (shared_source_) {
    refreshFromSnapshot();
  }

  // Only a pointer copy under the cloud lock
  pcl::PointCloud<pcl::PointXYZ>::ConstPtr cloud;
  int64_t stamp_ns = 0;
  {
    std::lock_guard<std::mutex> lock(mutex_cloud);
    cloud = cloud_;
    stamp_ns = cloud_stamp_ns_;
  }
  // Task 1.4: obstacles no longer observed (or a stalled LIO/dog_map) must
  // disappear. The stale cloud is dropped here; the revisit of the last bounds
  // just below still happens, so the previously marked cells get cleared.
  if (cloud && clock_ && isCloudStale(clock_->now().nanoseconds(), stamp_ns, max_cloud_age_)) {
    cloud.reset();
  }

  // Previously marked region must be revisited so stale obstacles get cleared
  if (has_last_bounds_) {
    *min_x = std::min(*min_x, last_min_x_);
    *min_y = std::min(*min_y, last_min_y_);
    *max_x = std::max(*max_x, last_max_x_);
    *max_y = std::max(*max_y, last_max_y_);
  }
  has_last_bounds_ = false;
  if (!cloud || cloud->empty()) {
    return;
  }

  const double res = getResolution();
  const double ox = getOriginX();
  const double oy = getOriginY();
  const int size_x = static_cast<int>(getSizeInCellsX());
  const int size_y = static_cast<int>(getSizeInCellsY());
  const double half = cloud_resolution_ / 2.0;
  const double eps = 1e-6;
  double cur_min_x = std::numeric_limits<double>::max();
  double cur_min_y = std::numeric_limits<double>::max();
  double cur_max_x = std::numeric_limits<double>::lowest();
  double cur_max_y = std::numeric_limits<double>::lowest();

  for (const auto & point : cloud->points) {
    // costmap cell range [lo, hi] covered by the coarse cell centred on this point
    int x0 = static_cast<int>(std::floor((point.x - half - ox) / res + eps));
    int x1 = static_cast<int>(std::ceil((point.x + half - ox) / res - eps)) - 1;
    int y0 = static_cast<int>(std::floor((point.y - half - oy) / res + eps));
    int y1 = static_cast<int>(std::ceil((point.y + half - oy) / res - eps)) - 1;
    if (x1 < x0) x1 = x0;
    if (y1 < y0) y1 = y0;
    if (x1 < 0 || y1 < 0 || x0 >= size_x || y0 >= size_y) {
      continue;
    }
    x0 = std::max(x0, 0);
    y0 = std::max(y0, 0);
    x1 = std::min(x1, size_x - 1);
    y1 = std::min(y1, size_y - 1);
    plists.emplace_back(
      static_cast<unsigned int>(x0), static_cast<unsigned int>(y0), static_cast<unsigned int>(x1),
      static_cast<unsigned int>(y1));
    cur_min_x = std::min(cur_min_x, ox + x0 * res);
    cur_min_y = std::min(cur_min_y, oy + y0 * res);
    cur_max_x = std::max(cur_max_x, ox + (x1 + 1) * res);
    cur_max_y = std::max(cur_max_y, oy + (y1 + 1) * res);
  }
  if (plists.empty()) {
    return;
  }
  *min_x = std::min(*min_x, cur_min_x);
  *min_y = std::min(*min_y, cur_min_y);
  *max_x = std::max(*max_x, cur_max_x);
  *max_y = std::max(*max_y, cur_max_y);
  last_min_x_ = cur_min_x;
  last_min_y_ = cur_min_y;
  last_max_x_ = cur_max_x;
  last_max_y_ = cur_max_y;
  has_last_bounds_ = true;
}

// Shared mode: turn the latest dog_map snapshot into cloud_ (global frame).
// Rebuilt only when the snapshot version changes.
void FastLayer::refreshFromSnapshot()
{
  auto snap = dog_map::SnapshotRegistry::instance().latest();
  if (!snap) {
    RCLCPP_WARN_THROTTLE(
      logger_, *clock_, 5000, "fast_layer: no dog_map snapshot yet (source=shared), treating as empty");
    return;
  }
  if (snap->version == shared_version_) {
    return;
  }
  global_frame_ = layered_costmap_->getGlobalFrameID();
  auto cloud = std::make_shared<pcl::PointCloud<pcl::PointXYZ>>();
  cloud->reserve(snap->points.size());
  for (const auto & p : snap->points) {
    cloud->points.emplace_back(p.x, p.y, 0.0f);
  }
  cloud->width = static_cast<uint32_t>(cloud->points.size());
  cloud->height = 1;
  if (snap->frame_id != global_frame_ && !cloud->empty()) {
    try {
      geometry_msgs::msg::TransformStamped ts =
        tf_->lookupTransform(global_frame_, snap->frame_id, tf2::TimePointZero);
      Eigen::Matrix4f m = tf2::transformToEigen(ts).matrix().cast<float>();
      auto transformed = std::make_shared<pcl::PointCloud<pcl::PointXYZ>>();
      pcl::transformPointCloud(*cloud, *transformed, m);
      cloud = transformed;
    } catch (...) {
      RCLCPP_WARN_THROTTLE(
        logger_, *clock_, 5000, "Could not transform snapshot from frame %s to frame %s",
        snap->frame_id.c_str(), global_frame_.c_str());
      return;  // keep the previous cloud; the age check still applies
    }
  }
  shared_version_ = snap->version;
  std::lock_guard<std::mutex> lock(mutex_cloud);
  cloud_ = cloud;
  cloud_stamp_ns_ = snap->stamp_ns;
}

// void FastLayer::matchSize() {}

void FastLayer::reset() {}

void FastLayer::updateCosts(
  nav2_costmap_2d::Costmap2D & master_grid, int min_i, int min_j, int max_i, int max_j)
{
  // std::lock_guard<std::mutex> lock(mutex_cloud);
  std::lock_guard<Costmap2D::mutex_t> guard(*getMutex());
  for (const auto & rect : plists) {
    for (unsigned int my = rect.my0; my <= rect.my1; ++my) {
      for (unsigned int mx = rect.mx0; mx <= rect.mx1; ++mx) {
        master_grid.setCost(mx, my, nav2_costmap_2d::LETHAL_OBSTACLE);
      }
    }
  }
  plists.clear();
}
void FastLayer::deactivate() {}
void FastLayer::activate() {}

void FastLayer::pointCloudCallback(const sensor_msgs::msg::PointCloud2::SharedPtr msg)
{
  // Process the incoming point cloud message
  std::string frame_id = msg->header.frame_id;
  global_frame_ = layered_costmap_->getGlobalFrameID();
  if (frame_id != global_frame_) {
    try {
      geometry_msgs::msg::TransformStamped transform_stamped =
        tf_->lookupTransform(global_frame_, frame_id, tf2::TimePointZero);
      Eigen::Matrix4f eigen_transform =
        tf2::transformToEigen(transform_stamped).matrix().cast<float>();
      // Convert/transform outside the lock, then swap in the pointer
      pcl::PointCloud<pcl::PointXYZ> cloud_temp;
      pcl::fromROSMsg(*msg, cloud_temp);
      auto transformed_cloud = std::make_shared<pcl::PointCloud<pcl::PointXYZ>>();
      pcl::transformPointCloud(cloud_temp, *transformed_cloud, eigen_transform);
      std::lock_guard<std::mutex> lock(mutex_cloud);
      cloud_ = transformed_cloud;
      cloud_stamp_ns_ = clock_->now().nanoseconds();

    } catch (...) {
      RCLCPP_WARN(
        logger_, "Could not transform point cloud from frame %s to frame %s", frame_id.c_str(),
        global_frame_.c_str());
      return;
    }
  } else {
    auto cloud = std::make_shared<pcl::PointCloud<pcl::PointXYZ>>();
    pcl::fromROSMsg(*msg, *cloud);
    std::lock_guard<std::mutex> lock(mutex_cloud);
    cloud_ = cloud;
    cloud_stamp_ns_ = clock_->now().nanoseconds();
  }
}

}  // namespace fast_layer
#include "pluginlib/class_list_macros.hpp"
PLUGINLIB_EXPORT_CLASS(fast_layer::FastLayer, nav2_costmap_2d::Layer)