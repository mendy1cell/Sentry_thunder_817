#include <chrono>
#include <cmath>
#include <memory>
#include <mutex>
#include <string>

#include <gz/math/Pose3.hh>
#include <gz/math/Quaternion.hh>
#include <gz/msgs/twist.pb.h>
#include <gz/plugin/Register.hh>
#include <gz/sim/Model.hh>
#include <gz/sim/System.hh>
#include <gz/sim/Util.hh>
#include <gz/transport/Node.hh>
#include <sdf/Element.hh>

namespace gz_livox_simulation {
namespace {
constexpr char kDefaultCommandTopic[] = "/cmd_vel_chassis";

struct PlanarVelocity final {
  double forward{0.0};
  double lateral{0.0};
  double yaw{0.0};
};
}

class HolonomicPoseSystem final : public gz::sim::System,
                                   public gz::sim::ISystemConfigure,
                                   public gz::sim::ISystemPreUpdate {
public:
  void Configure(const gz::sim::Entity &entity,
                 const std::shared_ptr<const sdf::Element> &sdf,
                 gz::sim::EntityComponentManager &ecm,
                 gz::sim::EventManager &) override {
    model_ = gz::sim::Model(entity);
    if (!model_.Valid(ecm)) {
      gzerr << "Holonomic pose system must be attached to a model\n";
      return;
    }

    const std::string topic =
        sdf->Get<std::string>("topic", kDefaultCommandTopic).first;
    configured_ = transport_.Subscribe(topic, &HolonomicPoseSystem::OnCommand,
                                        this);
    if (!configured_) {
      gzerr << "Failed to subscribe to holonomic command topic " << topic
            << '\n';
    }
  }

  void PreUpdate(const gz::sim::UpdateInfo &info,
                 gz::sim::EntityComponentManager &ecm) override {
    if (!configured_ || info.paused ||
        info.dt <= std::chrono::steady_clock::duration::zero()) {
      return;
    }

    PlanarVelocity command;
    {
      const std::lock_guard<std::mutex> lock(command_mutex_);
      if (!command_received_) {
        return;
      }
      command = command_;
    }

    const double seconds = std::chrono::duration<double>(info.dt).count();
    gz::math::Pose3d pose = gz::sim::worldPose(model_.Entity(), ecm);
    const double yaw = pose.Rot().Yaw();
    pose.Pos().X() +=
        (std::cos(yaw) * command.forward - std::sin(yaw) * command.lateral) *
        seconds;
    pose.Pos().Y() +=
        (std::sin(yaw) * command.forward + std::cos(yaw) * command.lateral) *
        seconds;
    const gz::math::Vector3d rpy = pose.Rot().Euler();
    pose.Rot() =
        gz::math::Quaterniond(rpy.X(), rpy.Y(), yaw + command.yaw * seconds);
    model_.SetWorldPoseCmd(ecm, pose);
  }

private:
  void OnCommand(const gz::msgs::Twist &message) {
    const std::lock_guard<std::mutex> lock(command_mutex_);
    command_ = {message.linear().x(), message.linear().y(),
                message.angular().z()};
    command_received_ = true;
  }

  gz::sim::Model model_{gz::sim::kNullEntity};
  gz::transport::Node transport_;
  std::mutex command_mutex_;
  PlanarVelocity command_;
  bool configured_{false};
  bool command_received_{false};
};
}

GZ_ADD_PLUGIN(gz_livox_simulation::HolonomicPoseSystem, gz::sim::System,
              gz_livox_simulation::HolonomicPoseSystem::ISystemConfigure,
              gz_livox_simulation::HolonomicPoseSystem::ISystemPreUpdate)
GZ_ADD_PLUGIN_ALIAS(gz_livox_simulation::HolonomicPoseSystem,
                    "gz_livox_simulation::HolonomicPoseSystem")
