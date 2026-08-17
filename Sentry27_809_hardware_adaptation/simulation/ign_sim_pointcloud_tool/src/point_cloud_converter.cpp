#include "ign_sim_pointcloud_tool/point_cloud_converter.hpp"

#include <cmath>
#include <memory>

#include "pcl_conversions/pcl_conversions.h"

namespace ign_sim_pointcloud_tool
{
PointCloudConverter::PointCloudConverter(const rclcpp::NodeOptions & options)
: rclcpp::Node("point_cloud_converter", options)
{
  this->declare_parameter<std::string>("pcd_topic", "/livox/lidar/pointcloud");
  this->declare_parameter<std::string>("output_topic", "/velodyne_points");
  this->declare_parameter<int>("n_scan", 32);
  this->declare_parameter<int>("horizon_scan", 1875);
  this->declare_parameter<double>("ang_bottom", 7.0);
  this->declare_parameter<double>("ang_res_y", 1.84375);

  pcd_topic_ = this->get_parameter("pcd_topic").as_string();
  output_topic_ = this->get_parameter("output_topic").as_string();
  n_scan_ = this->get_parameter("n_scan").as_int();
  horizon_scan_ = this->get_parameter("horizon_scan").as_int();
  ang_bottom_ = static_cast<float>(this->get_parameter("ang_bottom").as_double());
  ang_res_y_ = static_cast<float>(this->get_parameter("ang_res_y").as_double());

  pcd_sub_ = this->create_subscription<sensor_msgs::msg::PointCloud2>(
    pcd_topic_, rclcpp::SensorDataQoS(),
    std::bind(&PointCloudConverter::lidarHandle, this, std::placeholders::_1));

  pcd_pub_ = this->create_publisher<sensor_msgs::msg::PointCloud2>(
    output_topic_, rclcpp::SensorDataQoS());

  RCLCPP_INFO(
    this->get_logger(), "Converting simulation pointcloud from %s to %s",
    pcd_topic_.c_str(), output_topic_.c_str());
}

void PointCloudConverter::lidarHandle(const sensor_msgs::msg::PointCloud2::SharedPtr pc_msg)
{
  pcl::PointCloud<pcl::PointXYZ>::Ptr original_pc(new pcl::PointCloud<pcl::PointXYZ>());
  pcl::PointCloud<PointXYZIRT>::Ptr converted_pc(new pcl::PointCloud<PointXYZIRT>());

  pcl::fromROSMsg(*pc_msg, *original_pc);
  converted_pc->points.reserve(original_pc->points.size());

  for (size_t point_id = 0; point_id < original_pc->points.size(); ++point_id) {
    PointXYZIRT new_point;
    const auto & old_point = original_pc->points[point_id];

    new_point.x = old_point.x;
    new_point.y = old_point.y;
    new_point.z = old_point.z;
    new_point.intensity = 0.0F;

    const float horizontal_range = std::sqrt(new_point.x * new_point.x + new_point.y * new_point.y);
    const float vertical_angle =
      std::atan2(new_point.z, horizontal_range) * 180.0F / static_cast<float>(M_PI);
    const int row_id = static_cast<int>((vertical_angle + ang_bottom_) / ang_res_y_);

    if (row_id < 0 || row_id >= n_scan_) {
      continue;
    }

    new_point.ring = static_cast<uint16_t>(row_id);
    new_point.time = static_cast<float>(point_id % horizon_scan_) * 0.1F /
      static_cast<float>(horizon_scan_);

    converted_pc->points.push_back(new_point);
  }

  publishPoints<PointXYZIRT>(converted_pc, *pc_msg);
}

template <typename T>
void PointCloudConverter::publishPoints(
  const typename pcl::PointCloud<T>::Ptr & new_pc, const sensor_msgs::msg::PointCloud2 & old_msg)
{
  new_pc->is_dense = false;

  sensor_msgs::msg::PointCloud2 pc_new_msg;
  pcl::toROSMsg(*new_pc, pc_new_msg);
  pc_new_msg.header = old_msg.header;

  pcd_pub_->publish(pc_new_msg);
}

}  // namespace ign_sim_pointcloud_tool

#include "rclcpp_components/register_node_macro.hpp"
RCLCPP_COMPONENTS_REGISTER_NODE(ign_sim_pointcloud_tool::PointCloudConverter)
