

#include <atomic>
#include <memory>

#include <rclcpp/rclcpp.hpp>

#include "ros/ROSWrapper.h"
#include "lio/super_lio_reloc.h"


using namespace LI2Sup;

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
    [lio, &save_requested]() {
      lio->process();
      if (save_requested.exchange(false, std::memory_order_acq_rel)) {
        lio->saveMap();
      }
    },
    data_wrapper->getSensorCallbackGroup()
  );

  rclcpp::spin(data_wrapper);

  lio->saveMap();
  lio->printTimeRecord();

  rclcpp::shutdown();
  return 0;
}
