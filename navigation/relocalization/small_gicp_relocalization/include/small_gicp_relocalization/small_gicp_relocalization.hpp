// Copyright 2025 Lihan Chen
//
// Licensed under the Apache License, Version 2.0 (the "License");
// you may not use this file except in compliance with the License.
// You may obtain a copy of the License at
//
//     http://www.apache.org/licenses/LICENSE-2.0
//
// Unless required by applicable law or agreed to in writing, software
// distributed under the License is distributed on an "AS IS" BASIS,
// WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
// See the License for the specific language governing permissions and
// limitations under the License.
// Modified 2026 Thunder Team

#ifndef SMALL_GICP_RELOCALIZATION__SMALL_GICP_RELOCALIZATION_HPP_
#define SMALL_GICP_RELOCALIZATION__SMALL_GICP_RELOCALIZATION_HPP_

#include <atomic>
#include <condition_variable>
#include <cstdint>
#include <deque>
#include <limits>
#include <memory>
#include <mutex>
#include <optional>
#include <string>
#include <thread>
#include <vector>

#include "geometry_msgs/msg/pose_with_covariance_stamped.hpp"
#include "geometry_msgs/msg/transform_stamped.hpp"
#include "nav_msgs/msg/odometry.hpp"
#include "pcl/io/pcd_io.h"
#include "rclcpp/rclcpp.hpp"
#include "sensor_msgs/msg/point_cloud2.hpp"
#include "std_msgs/msg/bool.hpp"
#include "std_msgs/msg/string.hpp"
#include "std_srvs/srv/trigger.hpp"
#include "thunder_interfaces/msg/reloc_jump_event.hpp"
#include "small_gicp/ann/kdtree_omp.hpp"
#include "small_gicp/factors/gicp_factor.hpp"
#include "small_gicp/pcl/pcl_point.hpp"
#include "small_gicp/registration/reduction_omp.hpp"
#include "small_gicp/registration/registration.hpp"
#include "small_gicp_relocalization/descriptor_search.hpp"
#include "small_gicp_relocalization/component_params.hpp"
#include "small_gicp_relocalization/gicp_target.hpp"
#include "small_gicp_relocalization/global_reloc.hpp"
#include "small_gicp_relocalization/ground_planarity.hpp"
#include "small_gicp_relocalization/initial_guess.hpp"
#include "small_gicp_relocalization/lio_health.hpp"
#include "small_gicp_relocalization/localization_state_machine.hpp"
#include "small_gicp_relocalization/map_bundle.hpp"
#include "small_gicp_relocalization/map_odom_estimator.hpp"
#include "small_gicp_relocalization/observability.hpp"
#include "small_gicp_relocalization/pose2.hpp"
#include "small_gicp_relocalization/self_map.hpp"
#include "tf2_ros/buffer.h"
#include "tf2_ros/transform_broadcaster.h"
#include "tf2_ros/transform_listener.h"

namespace small_gicp_relocalization
{

class SmallGicpRelocalizationNode : public rclcpp::Node
{
public:
  explicit SmallGicpRelocalizationNode(const rclcpp::NodeOptions & options);
  // Stops and joins the global search worker.
  ~SmallGicpRelocalizationNode() override;

private:
  using CovarianceCloud = pcl::PointCloud<pcl::PointCovariance>;
  using CovarianceTree = small_gicp::KdTree<CovarianceCloud>;
  using GicpRegistration = small_gicp::Registration<
    small_gicp::GICPFactor, small_gicp::ParallelReductionOMP, small_gicp::RestrictDoFFactor>;

  // What a registration cycle aligns from, decided under the lock.
  enum class GuessKind
  {
    kNone,      // no registration this cycle (LOST without a seed)
    kSeed,      // pending seed (operator, spawn prior or internal restart seed)
    kInitPose,  // INITIALIZING from the configured init_pose
    kTracking,  // NORMAL / OBS_DEGRADED from the estimator pose
    kRecovery   // SUSPECT from the last trusted map->odom
  };

  struct RegistrationPlan
  {
    GuessKind kind{GuessKind::kNone};
    Eigen::Isometry3d guess{Eigen::Isometry3d::Identity()};
    // false: no usable guess (init_pose required a seed that has not arrived).
    bool available{true};
    LocalizationState state{LocalizationState::INITIALIZING};
    std::uint64_t seed_generation{0};
    // The seed is the node's own LIO restart recovery seed (no operator).
    bool seed_internal{false};
    // lio_epoch_ at planning time; a LIO fault or restart during GICP makes the
    // result stale.
    std::uint64_t lio_epoch{0};
  };

  // Outcome of one GICP run, before it is judged against the state machine.
  struct RegistrationEval
  {
    bool quality_ok{false};   // inliers, mean error, finite, planarity
    // Rejected only for its residual while well supported: finite, planar,
    // inliers >= min_registration_inliers, but mean_error > the maximum.
    bool mismatch{false};
    bool continuous{false};   // within the correction limits of the guess
    bool finite{false};       // T_target_source is finite; obs, z, grounded are valid
    double mean_error{std::numeric_limits<double>::infinity()};
    ObservabilityResult obs;
    Pose2 z;                  // observation (x, y, yaw) of map->odom
    Eigen::Isometry3d grounded{Eigen::Isometry3d::Identity()};  // 3D map->odom to publish
  };

  // One GICP run: the evaluation plus the numbers that are logged.
  struct GicpRun
  {
    RegistrationEval eval;
    std::size_t inliers{0};
    double mean_error{std::numeric_limits<double>::infinity()};
    bool converged{false};
    bool planar{true};
    GroundPlanarity ground{0.0, 0.0, true};
  };

  // ---- Global relocalization (Scan Context candidates + GICP verification) ----

  enum class GlobalMode
  {
    kGlobal,        // whole bundle, no prior
    kSpawnPrior,    // only candidates around the spawn prior (no fallback)
    kSuspectLocal,  // around the last trusted map->base, plus a few global ones
    kLostLocal,     // LOST: only around the last trusted map->base (lost_radius, no yaw prior)
    kLostGlobal     // LOST: whole bundle, no prior (the restricted search ended without a pose)
  };

  static const char * modeName(GlobalMode mode);
  // "lost restricted (r=8.0 m)" / "lost unrestricted" for the two automatic LOST
  // modes, empty for the others. Prefix of the global status text.
  static std::string lostModeLabel(GlobalMode mode, const std::optional<PositionPrior> & prior);

  struct BufferedScan
  {
    std::shared_ptr<const pcl::PointCloud<pcl::PointXYZ>> cloud;  // odom frame
    rclcpp::Time stamp;
    double received_s{0.0};  // node clock
  };

  struct GlobalTrigger
  {
    GlobalMode mode{GlobalMode::kGlobal};
    bool forced{false};
    std::optional<PositionPrior> prior;
  };

  // The map data of the GICP and the global search. Both pointers are
  // immutable objects that are swapped as a whole (the self map is rebuilt
  // while the node runs); a consumer copies them once with currentMap() at the
  // start of a run or job and works on that copy.
  struct MapView
  {
    std::shared_ptr<const GicpTarget> target;  // nullptr: no GICP possible yet
    std::shared_ptr<const MapBundle> bundle;   // nullptr: no global search possible
  };

  // Everything the worker needs; immutable once queued.
  struct GlobalSearchJob
  {
    std::uint64_t id{0};
    // The map the search runs against (copied when the job is built).
    std::shared_ptr<const GicpTarget> target;
    std::shared_ptr<const MapBundle> bundle;
    GlobalMode mode{GlobalMode::kGlobal};
    bool forced{false};
    std::optional<PositionPrior> prior;
    std::vector<std::shared_ptr<const pcl::PointCloud<pcl::PointXYZ>>> scans;  // odom frame
    // odom->base_link at the newest scan: the reference of the query frame.
    Eigen::Isometry3d ref_odom_to_base{Eigen::Isometry3d::Identity()};
    // Situation at launch; the result is discarded when it no longer holds.
    LocalizationState launch_state{LocalizationState::LOST};
    std::uint64_t lio_epoch{0};
    std::uint64_t seed_generation{0};
    std::uint64_t adopt_generation{0};
  };

  enum class GlobalOutcome
  {
    kAccepted,
    kAmbiguous,
    kAboveMaxError,  // the best hypothesis is above global_reloc.max_accept_mean_error
    kNoValidHypothesis,
    kNoCandidates,
    kInsufficientPoints,
    kAborted
  };

  struct GlobalSearchResult
  {
    GlobalSearchJob job;  // the scans are dropped by the worker
    GlobalOutcome outcome{GlobalOutcome::kAborted};
    std::size_t query_points{0};
    std::size_t candidate_count{0};
    int hypotheses{0};
    double elapsed_s{0.0};
    // kAccepted: the winner.
    Candidate candidate;
    Pose2 map_to_base;
    double mean_error{0.0};
    RegistrationEval eval;
    // Candidate search diagnostics: descriptor pool size and the distance
    // range of the distinct places that were verified.
    std::size_t pool_count{0};
    double candidate_distance_min{0.0};
    double candidate_distance_max{0.0};
    // kAmbiguous: the two poses (map->base) and their mean errors.
    // kAboveMaxError: the best pose in pose_a / error_a.
    Pose2 pose_a;
    Pose2 pose_b;
    double error_a{0.0};
    double error_b{0.0};
  };

  void registeredPcdCallback(const sensor_msgs::msg::PointCloud2::SharedPtr msg);
  void loadGlobalMap(const std::string & file_name);
  // A registration object configured like register_ (3-DoF masks with
  // constrain_to_ground); every thread that runs GICP needs its own.
  std::unique_ptr<GicpRegistration> makeRegistration() const;
  // One GICP run against `target` (shared, read-only) from `guess` (map->odom).
  // `odom_to_base` is the grounding reference (identity without
  // constrain_to_ground). Safe to call from any thread with its own `reg`.
  GicpRun runGicp(
    GicpRegistration & reg, const GicpTarget & target, const CovarianceCloud & source,
    const Eigen::Isometry3d & guess, const Eigen::Isometry3d & odom_to_base,
    int num_threads) const;
  // The current target / bundle (a consistent pair), copied under map_mutex_.
  MapView currentMap() const;
  // Installs a new target / bundle pair (self map rebuild); thread-safe.
  void installMap(
    std::shared_ptr<const GicpTarget> target, std::shared_ptr<const MapBundle> bundle);
  void performRegistration();
  void publishTransform();
  void initialPoseCallback(const geometry_msgs::msg::PoseWithCovarianceStamped::SharedPtr msg);
  void seedCallback(const geometry_msgs::msg::TransformStamped::SharedPtr msg);
  // Converts a map->base pose into a map->odom seed with the latest
  // odom->base TF. Shared by /initialpose and the spawn prior. Returns
  // nullopt (and logs) if the TF is not available.
  std::optional<Eigen::Isometry3d> mapPoseToMapToOdom(const Eigen::Isometry3d & map_to_base);
  // Queues the spawn prior as the initial pending seed (once, only before the
  // first accepted result and only if no other seed is pending). Not used in
  // self map mode (see startSelfMapIfReady()).
  void applySpawnPriorIfNeeded();

  // ---- self map mode (no prior map) ----
  // 20 Hz: once the first odom->base sample exists, INITIALIZING -> NORMAL with
  // map->odom = init_pose (or the spawn prior pose). Takes state_mutex_.
  void startSelfMapIfReady();
  // Under state_mutex_, from the registration cycle: feeds the registered
  // cloud of this cycle to the builder when the pose is trustworthy and
  // schedules a rebuild of the target / bundle.
  void updateSelfMap(
    const pcl::PointCloud<pcl::PointXYZ> & cloud, const rclcpp::Time & scan_time);
  // Under state_mutex_: hands a new snapshot to the background thread when the
  // builder changed, refresh_period_s passed and the thread is idle.
  void maybeRefreshSelfMap(double now_s);
  // Background thread: snapshot -> target + bundle -> installMap().
  void selfMapWorkerLoop();
  // Under state_mutex_: the global status text while the self map is too small.
  void updateSelfMapSearchStatus(double now_s);
  std::string selfMapTooSmallText() const;

  // The next two run under state_mutex_.
  RegistrationPlan planRegistration() const;
  // Judges a GICP result for `plan.kind`, feeds the estimator and the state
  // machine and updates the published pose. Returns true when the result was
  // accepted (reloc_status).
  bool applyRegistration(const RegistrationPlan & plan, const RegistrationEval & eval);
  // Takes the registered result as the new trusted map->odom.
  void adoptResult(const RegistrationEval & eval);
  // Anchors last_trusted_* at result_t_ and the latest odom->base.
  void anchorTrusted();
  // Logs a state transition and publishes the new state; `changed` is the
  // return value of the state machine event.
  // A non-empty `reason_override` replaces the transition reason (and is
  // published even when the state did not change).
  void handleStateChange(bool changed, const std::string & reason_override = std::string());
  void queueInternalSeed(const Eigen::Isometry3d & map_to_odom);
  // ++lio_epoch_ and drops the scan buffer (the odom frame is in doubt).
  void bumpLioEpoch();

  // ---- global relocalization; the first group runs under state_mutex_ ----
  void pushScan(
    const std::shared_ptr<const pcl::PointCloud<pcl::PointXYZ>> & cloud,
    const rclcpp::Time & stamp, double now_s);
  void pruneScanBuffer(double now_s);
  void clearScanBuffer();
  bool scanBufferWarm(double now_s) const;
  // The automatic trigger for the current state, if any.
  std::optional<GlobalTrigger> globalTrigger(double now_s);
  bool launchGlobalSearch(const GlobalTrigger & trigger, double now_s);
  void applyGlobalResult(const GlobalSearchResult & result, double now_s);
  void setGlobalStatus(const std::string & status);
  // 10 Hz: collects a finished search and starts a new one when a trigger fires.
  void globalRelocTick();
  void relocalizeService(
    const std::shared_ptr<std_srvs::srv::Trigger::Request> request,
    std::shared_ptr<std_srvs::srv::Trigger::Response> response);
  // Worker thread side; touches neither state_mutex_ nor any member that the
  // executor thread mutates (only the job's immutable target and bundle and
  // the params).
  void globalWorkerLoop();
  GlobalSearchResult runGlobalSearch(const GlobalSearchJob & job, GicpRegistration & reg) const;
  bool submitGlobalJob(GlobalSearchJob job);
  std::optional<GlobalSearchResult> takeGlobalResult();
  bool globalBusy();

  // 20 Hz: reads odom->base_link, feeds LioHealth and handles its events.
  void pollLioHealth();
  // 100+ Hz: processes /localization/odometry immediately on arrival to eliminate
  // the up-to-50 ms LIO-restart teleport window.
  void odometryCallback(const nav_msgs::msg::Odometry::SharedPtr msg);
  // Shared LioHealth event handler; must be called with state_mutex_ held.
  LioEvent processLioHealthSampleLocked(
    double now_s, const Eigen::Isometry3d & sample, bool force_restart);
  geometry_msgs::msg::TransformStamped buildTransformStamped(
    const Eigen::Isometry3d & map_to_odom, const builtin_interfaces::msg::Time & stamp) const;
  std::optional<thunder_interfaces::msg::RelocJumpEvent> makeJumpEventIfTriggered(
    const Eigen::Isometry3d & prev_map_to_odom, const Eigen::Isometry3d & new_map_to_odom,
    bool lio_restarted, const builtin_interfaces::msg::Time & stamp) const;
  // Time base of LioHealth: active sim time, else a monotonic clock (immune
  // to NTP steps of the system clock).
  double lioClockSeconds();
  // Acceptance limit of the LIO restart recovery seed: the global search
  // limit (it adopts an unconfirmed pose too), capped by the tracking gate.
  double internalSeedMaxMeanError() const;
  void publishPoseTrusted(bool force);
  void publishState();
  void publishStatusTopics();

  rclcpp::Subscription<sensor_msgs::msg::PointCloud2>::SharedPtr pcd_sub_;
  rclcpp::Subscription<geometry_msgs::msg::PoseWithCovarianceStamped>::SharedPtr initial_pose_sub_;
  rclcpp::Subscription<geometry_msgs::msg::TransformStamped>::SharedPtr seed_sub_;
  rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr odom_sub_;

  int num_threads_;
  int num_neighbors_;
  float global_leaf_size_;
  float registered_leaf_size_;
  float max_dist_sq_;
  int min_registration_inliers_;
  double max_registration_mean_error_;
  int max_iterations_;
  bool constrain_to_ground_;
  double map_ground_z_;
  double max_registration_translation_correction_;
  double max_registration_yaw_correction_;
  bool require_seed_for_initial_alignment_;
  int seed_max_attempts_;
  double max_ground_height_error_;
  double max_ground_tilt_rad_;
  bool spawn_prior_enabled_{false};
  // Spawn point as map->base; only valid when spawn_prior_enabled_.
  Eigen::Isometry3d spawn_prior_map_to_base_{Eigen::Isometry3d::Identity()};
  bool spawn_prior_applied_{false};
  std::vector<double> init_pose_;
  ObservabilityParams observability_params_;

  std::string map_frame_;
  std::string odom_frame_;
  std::string prior_pcd_file_;
  std::string robot_base_frame_;
  std::string input_cloud_topic_;
  std::string seed_topic_;
  std::string odometry_topic_;
  std::string reloc_jump_topic_;
  double max_tracking_step_translation_{0.25};
  double max_tracking_step_yaw_{0.20};
  int tracking_jump_confirm_count_{2};
  double jump_event_translation_thresh_{0.15};
  double jump_event_yaw_thresh_{0.15};
  rclcpp::Time last_scan_time_;
  Eigen::Isometry3d map_to_prior_pcd_;
  // map->odom (3D) matching the estimator pose: z and tilt come from the
  // ground constraint of the last adopted result.
  Eigen::Isometry3d result_t_;
  // Configured init_pose as map->odom; the fallback guess until a result is
  // accepted, so a rejected seed never leaves a stale guess behind.
  Eigen::Isometry3d init_pose_t_{Eigen::Isometry3d::Identity()};
  PendingSeed pending_seed_;
  std::int64_t pending_seed_stamp_ns_{};
  // The pending seed was queued internally (LIO restart recovery). An
  // operator, supervisor or spawn prior seed replaces it; it never replaces
  // one of those.
  bool pending_seed_internal_{false};

  // Estimation components and their bookkeeping; all guarded by state_mutex_.
  MapOdomEstimator estimator_;
  LocalizationStateMachine state_machine_;
  LioHealth lio_health_;
  bool lio_health_enabled_{false};
  bool lio_stale_{true};
  std::int64_t last_lio_stamp_ns_{0};
  std::int64_t last_odom_stamp_ns_{0};
  std::int64_t time_backwards_tolerance_ns_{1000000};
  bool has_published_map_to_odom_{false};
  Eigen::Isometry3d last_published_map_to_odom_{Eigen::Isometry3d::Identity()};
  bool has_odom_to_base_{false};
  Eigen::Isometry3d latest_odom_to_base_{Eigen::Isometry3d::Identity()};
  std::uint64_t lio_epoch_{0};
  // Last trusted map->odom / map->base. The base pose lags by
  // velocity_confirm_samples ticks (candidates) so that the samples of a
  // velocity fault that is not confirmed yet never become "trusted".
  Eigen::Isometry3d last_trusted_map_odom_{Eigen::Isometry3d::Identity()};
  Eigen::Isometry3d last_trusted_map_base_{Eigen::Isometry3d::Identity()};
  bool has_last_trusted_{false};
  std::deque<Eigen::Isometry3d> trusted_base_candidates_;
  std::size_t trusted_base_lag_{2};
  std::string state_reason_;
  std::optional<bool> published_trusted_;
  std::mutex state_mutex_;

  // Global relocalization. All of it is inactive (global_enabled_ == false)
  // without a map_bundle or a self map.
  std::string map_bundle_dir_;
  // The search is possible now: a bundle is loaded, or (self map) the installed
  // map has min_keyframes_for_search keyframes. Set by the self map thread.
  std::atomic<bool> global_enabled_{false};
  // The timer, the worker thread and the scan buffer exist (bundle or self map).
  bool global_machinery_{false};
  GlobalRelocParams global_params_;
  // Registration target and bundle: immutable objects, swapped as a pair under
  // map_mutex_ (the self map is rebuilt in the background). Read them only with
  // currentMap().
  mutable std::mutex map_mutex_;
  std::shared_ptr<const GicpTarget> target_;
  std::shared_ptr<const MapBundle> bundle_;
  // map_ground_z - bundle ground_z: height of base_link above the bundle floor, added to the
  // query heights so they are heights above the floor like the bundle descriptors.
  double query_height_offset_{0.0};
  // Guarded by state_mutex_:
  std::deque<BufferedScan> scan_buffer_;
  bool scan_buffer_started_{false};
  double scan_buffer_start_s_{0.0};
  double next_global_allowed_s_{0.0};
  bool force_global_requested_{false};
  // How the automatic LOST search went in the current LOST episode (reset on
  // entering LOST, see handleStateChange).
  LostPhase lost_phase_{LostPhase::kNotTried};
  bool init_wait_started_{false};
  double init_wait_start_s_{0.0};
  // Bumped whenever a result re-initializes the estimator (seed, recovery,
  // init_pose alignment, global search): a search launched before is stale.
  std::uint64_t adopt_generation_{0};
  std::uint64_t global_job_counter_{0};
  std::string global_status_;
  // Worker hand-over, guarded by global_mutex_ (never held together with a
  // blocking call; the worker takes no other lock).
  std::thread global_thread_;
  std::mutex global_mutex_;
  std::condition_variable global_cv_;
  std::optional<GlobalSearchJob> global_job_;        // queue of size 1
  std::optional<GlobalSearchResult> global_result_;  // size 1
  bool global_busy_{false};  // job queued, running or its result not collected yet
  std::atomic<bool> global_stop_{false};
  rclcpp::TimerBase::SharedPtr global_timer_;
  rclcpp::Service<std_srvs::srv::Trigger>::SharedPtr relocalize_srv_;

  // Self map mode (self_map.enabled): no prior map, the map frame is the LIO odom
  // frame at the start. Builder and bookkeeping are guarded by state_mutex_ and
  // only touched on the executor thread; the background thread only receives
  // immutable snapshots.
  SelfMapNodeParams self_map_params_;
  bool self_map_enabled_{false};
  bool self_map_started_{false};
  std::unique_ptr<SelfMapBuilder> self_map_builder_;
  std::size_t self_map_keyframes_{0};
  std::size_t self_map_points_{0};
  // Keyframes of the map installed by the background thread (target + bundle).
  std::atomic<std::size_t> self_map_installed_keyframes_{0};
  std::uint64_t self_map_submitted_version_{0};
  double self_map_last_submit_s_{-1.0e18};
  // lio_epoch_ / adopt_generation_ of the previous mapping cycle: a cycle in which
  // either changed may hold scans of two odom frames and is not mapped.
  std::uint64_t self_map_last_epoch_{0};
  std::uint64_t self_map_last_adopt_{0};
  // Background rebuild (single flight), guarded by self_map_mutex_.
  std::thread self_map_thread_;
  std::mutex self_map_mutex_;
  std::condition_variable self_map_cv_;
  std::shared_ptr<const SelfMapSnapshot> self_map_job_;
  bool self_map_busy_{false};
  bool self_map_stop_{false};

  pcl::PointCloud<pcl::PointXYZ>::Ptr global_map_;
  pcl::PointCloud<pcl::PointXYZ>::Ptr accumulated_cloud_;
  pcl::PointCloud<pcl::PointCovariance>::Ptr source_;

  rclcpp::Publisher<std_msgs::msg::Bool>::SharedPtr status_pub_;
  bool publish_status_{false};
  std::string status_topic_;
  std::string pose_trusted_topic_;
  std::string state_topic_;
  rclcpp::Publisher<std_msgs::msg::Bool>::SharedPtr pose_trusted_pub_;
  rclcpp::Publisher<std_msgs::msg::String>::SharedPtr state_pub_;
  rclcpp::Publisher<thunder_interfaces::msg::RelocJumpEvent>::SharedPtr reloc_jump_pub_;
  void publish_status(bool accepted);
  std::shared_ptr<small_gicp::KdTree<pcl::PointCloud<pcl::PointCovariance>>> source_tree_;
  std::shared_ptr<small_gicp::Registration<
    small_gicp::GICPFactor, small_gicp::ParallelReductionOMP, small_gicp::RestrictDoFFactor>>
    register_;

  rclcpp::TimerBase::SharedPtr transform_timer_;
  rclcpp::TimerBase::SharedPtr register_timer_;
  rclcpp::TimerBase::SharedPtr status_timer_;

  std::unique_ptr<tf2_ros::Buffer> tf_buffer_;
  std::unique_ptr<tf2_ros::TransformListener> tf_listener_;
  std::unique_ptr<tf2_ros::TransformBroadcaster> tf_broadcaster_;
};

}  // namespace small_gicp_relocalization

#endif  // SMALL_GICP_RELOCALIZATION__SMALL_GICP_RELOCALIZATION_HPP_
