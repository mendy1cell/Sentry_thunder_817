#pragma once
#include <pcl/common/transforms.h>
#include <pcl/point_types.h>
#include <pcl_conversions/pcl_conversions.h>

#include <nav2_costmap_2d/costmap_layer.hpp>
#include <nav2_costmap_2d/footprint.hpp>
#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/point_cloud2.hpp>
#include <tf2_eigen/tf2_eigen.hpp>

#include <cstdint>
#include <mutex>
namespace fast_layer
{
/*
  example
   fast_layer:
        plugin: "fast_layer::FastLayer"
        pointcloud_topic: <robot_namespace>/rog_map/inf_occ
        max_cloud_age: 0.5      # s, <=0 disables the staleness check
        source: topic           # topic | shared (dog_map SnapshotRegistry, same process)
  
  */
class FastLayer : public nav2_costmap_2d::CostmapLayer
{
public:
  FastLayer();
  virtual ~FastLayer();
  virtual void onInitialize();
  virtual void updateBounds(
    double robot_x, double robot_y, double robot_yaw, double * min_x, double * min_y,
    double * max_x, double * max_y);
  // void updateOrigin(double new_origin_x, double new_origin_y);
  // virtual void matchSize();
  virtual void reset();
  virtual bool isClearable() { return true; }
  virtual void updateCosts(
    nav2_costmap_2d::Costmap2D & master_grid, int min_i, int min_j, int max_i, int max_j);
  virtual void deactivate();
  virtual void activate();

protected:
  // void updateFootprint(
  //   double robot_x, double robot_y, double robot_yaw, double * min_x, double * min_y,
  //   double * max_x, double * max_y);

private:
  std::vector<geometry_msgs::msg::Point> transformed_footprint_;
  std::string global_frame_;
  bool rolling_window_;
  bool was_reset_;
  bool footprint_clearing_enabled_;
  std::mutex mutex_cloud;
  rclcpp::Clock::SharedPtr clock_;
  pcl::PointCloud<pcl::PointXYZ>::ConstPtr cloud_;  // swapped under mutex_cloud
  double cloud_resolution_;  // resolution of the incoming (coarse) grid, e.g. dog_map 0.05
  bool has_last_bounds_ = false;
  double last_min_x_ = 0.0, last_min_y_ = 0.0, last_max_x_ = 0.0, last_max_y_ = 0.0;

  // Rectangle of costmap cells (inclusive) covered by one coarse cloud cell
  struct pointt
  {
    unsigned int mx0, my0, mx1, my1;
    pointt(unsigned int mx0, unsigned int my0, unsigned int mx1, unsigned int my1)
    : mx0(mx0), my0(my0), mx1(mx1), my1(my1)
    {
    }
  };
  rclcpp::Subscription<sensor_msgs::msg::PointCloud2>::SharedPtr pointcloud_sub_;
  // Task 1.4: a cloud older than max_cloud_age_ (node clock at reception, or the
  // snapshot stamp in shared mode) is treated as empty; <= 0 disables it.
  double max_cloud_age_ = 0.5;
  int64_t cloud_stamp_ns_ = 0;  // guarded by mutex_cloud
  // Task 2.2: read dog_map's in-process snapshot instead of the topic.
  bool shared_source_ = false;
  uint64_t shared_version_ = 0;
  void refreshFromSnapshot();
  std::vector<pointt> plists;  // buffer 10 frames
  void pointCloudCallback(const sensor_msgs::msg::PointCloud2::SharedPtr msg);
};
}  // namespace fast_layer
