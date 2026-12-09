// Copyright 2026 HERO Sentry maintainers
// Licensed under the Apache License, Version 2.0.
// Modified 2026 Thunder Team

#ifndef SMALL_GICP_RELOCALIZATION__LIO_HEALTH_HPP_
#define SMALL_GICP_RELOCALIZATION__LIO_HEALTH_HPP_

#include <deque>

#include <Eigen/Geometry>

namespace small_gicp_relocalization
{

struct LioHealthParams
{
  // Velocity fault limits.
  double max_linear_speed = 6.0;  // [m/s]
  double max_yaw_rate = 20.0;     // [rad/s]
  // Speed and yaw rate are measured across a sliding window of this length
  // (chord between the oldest and the newest sample in it), so one jittery
  // sample cannot trigger a fault on its own.
  double velocity_window_s = 0.3;
  // Shorter spans are not evaluated.
  double velocity_min_span_s = 0.05;
  // The limit must be exceeded on this many consecutive samples.
  int velocity_confirm_samples = 2;

  // Restart: odom->base lands within restart_origin_radius of the origin while
  // the previous sample was farther than restart_min_prev_distance away.
  double restart_origin_radius = 0.3;       // [m]
  double restart_min_prev_distance = 1.0;   // [m]
  // Restart: time goes backwards by more than this.
  double time_backwards_tolerance_s = 1e-3;
  // Restart: the pose is exactly identity (within identity_epsilon) after a
  // sample that differed from identity by more than identity_reset_min_prev
  // (metres or radians).
  double identity_epsilon = 1e-9;
  double identity_reset_min_prev = 0.01;

  // No sample for longer than this is stale.
  double stale_timeout_s = 1.0;
};

enum class LioEvent
{
  kNone,
  kVelocityFault,  // rising edge of a velocity fault
  kRestart,        // odom->base was reset
  kDivergence      // non-finite pose; the sample is dropped
};

// LIO motion accumulated between two consumeMotion() calls, for
// MapOdomEstimator::predict().
struct LioMotion
{
  double distance_m = 0.0;  // planar path length
  double dyaw_rad = 0.0;    // sum of |yaw change|
  double dt_s = 0.0;        // sample time covered
};

// Watches the odom->base stream of the LIO. Not thread-safe.
class LioHealth
{
public:
  explicit LioHealth(const LioHealthParams & params = LioHealthParams());

  // Feeds one odom->base sample and reports what it revealed. After a restart
  // the history starts over from this sample.
  LioEvent addSample(double time_s, const Eigen::Isometry3d & odom_to_base);

  // Records a restart detected via backwards message timestamp on /localization/odometry.
  LioEvent forceRestart(double time_s, const Eigen::Isometry3d & odom_to_base);

  // No sample yet, or the newest one is older than stale_timeout_s at now_s.
  bool isStale(double now_s) const;
  bool hasSamples() const {return has_sample_;}

  // True while the velocity limit has been exceeded on at least
  // velocity_confirm_samples consecutive samples.
  bool velocityFaultActive() const;
  double windowSpeed() const {return window_speed_;}
  double windowYawRate() const {return window_yaw_rate_;}
  int restartCount() const {return restart_count_;}

  // Motion since the previous call; resets the accumulators. Steps that are
  // implausible by themselves (above the velocity limits) and restart steps
  // are not accumulated.
  LioMotion consumeMotion();

  void reset();

private:
  struct Entry
  {
    double t;
    Eigen::Vector3d p;
    double yaw_unwrapped;
  };

  void restartHistory(double time_s, const Eigen::Isometry3d & pose);

  LioHealthParams params_;
  bool has_sample_ = false;
  double last_t_ = 0.0;
  Eigen::Isometry3d last_pose_ = Eigen::Isometry3d::Identity();
  double last_yaw_ = 0.0;
  std::deque<Entry> window_;
  int exceed_count_ = 0;
  double window_speed_ = 0.0;
  double window_yaw_rate_ = 0.0;
  int restart_count_ = 0;
  LioMotion motion_;
};

// Seed for map->odom after a LIO restart: the robot is assumed to be where it
// was when last trusted, so map->odom = last_trusted_map_to_base *
// new_odom_to_base^-1 (identical to freezeMapToOdom()).
Eigen::Isometry3d restartRecoverySeed(
  const Eigen::Isometry3d & last_trusted_map_to_base, const Eigen::Isometry3d & new_odom_to_base);

}  // namespace small_gicp_relocalization

#endif  // SMALL_GICP_RELOCALIZATION__LIO_HEALTH_HPP_
