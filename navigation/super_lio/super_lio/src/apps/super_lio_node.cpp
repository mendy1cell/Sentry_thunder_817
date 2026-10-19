

#include <atomic>
#include <filesystem>
#include <memory>
#include <string>

#include <pcl/common/transforms.h>
#include <pcl/io/pcd_io.h>
#include <rclcpp/rclcpp.hpp>

#include "ros/ROSWrapper.h"
#include "lio/super_lio_reloc.h"


using namespace LI2Sup;

namespace {

// The estimator accumulates the map in its IMU-origin world; rewrite the
// final map in the published map frame (base_link origin) so a prior map
// saved here lines up with the TF and odometry used for relocalization.
void shiftSavedMapToPublishedFrame(const BaseFrameExtrinsic& base_frame) {
  if (!g_save_map || base_frame.identity()) {
    return;
  }
  const std::string path = g_save_map_dir + "/" + g_map_name;
  if (!std::filesystem::exists(path)) {
    return;
  }
  BASIC::PointCloudType cloud;
  if (pcl::io::loadPCDFile<BASIC::PointType>(path, cloud) != 0) {
    RCLCPP_ERROR(rclcpp::get_logger("super_lio"), "cannot reload saved map %s", path.c_str());
    return;
  }
  BASIC::PointCloudType shifted;
  pcl::transformPointCloud(cloud, shifted, base_frame.worldTransform());
  pcl::io::savePCDFileBinary(path, shifted);
  RCLCPP_INFO(rclcpp::get_logger("super_lio"),
              "saved map %s re-expressed in the base_link-origin map frame", path.c_str());
}

}  // namespace

int main(int argc, char** argv){
  rclcpp::init(argc, argv);

  ROSWrapper::Ptr data_wrapper = std::make_shared<ROSWrapper>();
  
  auto lio = std::make_shared<SuperLIO>();
  lio->setROSWrapper(data_wrapper);
  lio->init();

  std::atomic<bool> save_requested{false};
  data_wrapper->set_save_map_handler([&save_requested]() {
    if (!g_save_map) {
      return false;
    }
    save_requested.store(true, std::memory_order_release);
    return true;
  });

  auto timer = data_wrapper->create_wall_timer(
    std::chrono::milliseconds(2),
    [lio, data_wrapper, &save_requested]() {
      lio->process();
      if (save_requested.exchange(false, std::memory_order_acq_rel)) {
        lio->saveMap();
        shiftSavedMapToPublishedFrame(data_wrapper->baseFrame());
      }
    },
    data_wrapper->getSensorCallbackGroup()
  );

  rclcpp::spin(data_wrapper);

  lio->saveMap();
  shiftSavedMapToPublishedFrame(data_wrapper->baseFrame());
  lio->printTimeRecord();

  rclcpp::shutdown();
  return 0;
}
