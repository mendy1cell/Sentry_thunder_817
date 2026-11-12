#pragma once
// ============================================================================
// RmTrackerManager — TrackerManager plugin (T6).
//
// Endpoints (declare override, compile-time topics — G1/G6):
//   input_buffer  <InputFrameWithNNResults> "nn_front"   (ThunderDetector -> here)
//   output_buffer <TrackResult>             "track"      (here -> PlannerControl)
//   input_channel <ControlSignal>           "control"    (0x5A reset bit etc.)
// HARD RULE (G1): nn_rear is NEVER consumed here (rear chain has no tracker).
//
// Blocking contract (G13): blocks ONLY on nn_front wait_pop; control channel
// is non-blocking try_get_new polling.
// Error contract (G8): config parse+validate in declare() (fail-fast);
// everything in process() is try/catch wrapped; endpoint caches are members.
// ============================================================================

#include <chrono>
#include <memory>
#include <optional>
#include <cstdint>
#include <vector>

#include <Eigen/Dense>
#include <glog/logging.h>

#include "TrackerManager.hpp"
#include "latest_buffer/latest_buffer.hpp"
#include "latest_channel/latest_channel.hpp"
#include "plugin_topics.hpp"
#include "rune/rune_mode.hpp"
#include "rune/trajectory_compensator.hpp"
#include "shm_link/attitude_source.hpp"
#include "transform_tools/transform_tools.h"
#include "type/ECSData.hpp"

#include "foxglove_viz/foxglove_viz.hpp"
#include "foxglove_viz/viz_config.hpp"

#include "tracker_manager/armor_solver.hpp"
#include "tracker_manager/power_rune_adapt.hpp"
#include "tracker_manager/rune_solver.hpp"
#include "tracker_manager/tracker_config.hpp"
#include "tracker_manager/tracker_node_core.hpp"
#include "tracker_manager/estimator_recorder.hpp"

namespace app_plugin
{

class RmTrackerManager final : public ::TrackerManager
{
public:
    ~RmTrackerManager() override;
    void declare(app::Context & context) override;
    void process(const app::Context & context) override;

private:
    // ---- process() section helpers (pure extraction of the former
    // monolithic body — statement order and side effects unchanged) ----
    void ensureEndpoints(const app::Context & context);
    // Shared-memory attitude (ShmReceiveDecoder in use): replace the frame's
    // yaw/pitch/roll by the attitude interpolated at the image timestamp.
    // Returns false when the frame must be skipped (bridge link dead).
    // No-op (true) when the shm decoder is not configured.
    bool applyShmAttitude(InputFrameWithNNResults & frame);
    void ensureTrackerPublishers();
    // Control-signal poll + rate-limited frame-ecs sync log; returns this
    // round's steady-clock stamp (single read, reused by the PnP WARN
    // rate-limit inside solvePerArmorPnp).
    std::chrono::steady_clock::time_point pollControlSignal(
        const InputFrameWithNNResults & frame);
    transform_tools::TF buildTfChain(const ECSData & ecs_data,
                                     const tracker_manager::CameraExtrinsics & ext);
    void processPowerRunePath(const InputFrameWithNNResults & frame, AimMode mode);
    void processLegacyRunePath(const InputFrameWithNNResults & frame, AimMode mode,
                               const tracker_manager::CameraExtrinsics & ext,
                               const transform_tools::TF & odom_T_camera);
    void resetRuneState();
    // Per-armor PnP loop outputs: odom-frame armors for the tracker core +
    // the parallel per-frame observability vectors for the /pnp_* topics.
    struct PnpFrameResult
    {
        rm_auto_aim::Armors armors;
        std::vector<double> pnp_cam_x, pnp_cam_y, pnp_cam_z;
        std::vector<double> pnp_distance, pnp_yaw_deg;
        std::vector<double> pnp_odom_x, pnp_odom_y, pnp_odom_z;
        std::vector<double> pnp_init_err, pnp_final_err;
    };
    PnpFrameResult solvePerArmorPnp(const InputFrameWithNNResults & frame,
                                    const transform_tools::TF & odom_T_camera,
                                    const Eigen::Matrix3d & odom_R_camera,
                                    std::chrono::steady_clock::time_point now);
    void publishPnpCurves(const PnpFrameResult & pnp);
    void publishRawPnpScene(const rm_auto_aim::Armors & armors);
    tracker_manager::TargetSnapshot runTrackerCore(const rm_auto_aim::Armors & armors,
                                                   const InputFrameWithNNResults & frame,
                                                   const tracker_manager::CameraExtrinsics & ext);
    void publishTrackerState(const tracker_manager::TargetSnapshot & snapshot);
    void buildAndPublishCarScene(const tracker_manager::TargetSnapshot & snapshot);
    void logCycleStats(const tracker_manager::TargetSnapshot & snapshot);

    // ---- config + algorithm state (built in declare(), fail-fast) ----
    tracker_manager::TrackerConfig config_{};
    std::unique_ptr<tracker_manager::TrackerNodeCore> core_;
    std::unique_ptr<tracker_manager::ArmorPnPSolver> pnp_;
    std::unique_ptr<tracker_manager::RuneSolver> rune_solver_;   // T11 rune branch
    std::unique_ptr<rune::ResistanceCompensator> rune_compensator_;  // getFlyingTime (prediction horizon)
    std::unique_ptr<tracker_manager::EstimatorRecorder> estimator_recorder_;

    // ---- endpoint member cache (G8 #4: members, never function static) ----
    std::optional<LatestBuffer<InputFrameWithNNResults>::Subscriber> nn_input_;
    std::optional<LatestBuffer<TrackResult>::Publisher> track_output_;
    std::optional<LatestChannel<ControlSignal>::Subscriber> control_sub_;

    // ---- image-time attitude (only when ShmReceiveDecoder is the ecs source) ----
    std::unique_ptr<shm_link::AttitudeSource> attitude_source_;
    std::chrono::steady_clock::time_point last_attitude_log_{};

    // ---- foxglove publisher (created once, cached — foxglove_viz README §5.1).
    // Lazy creation is gated per-topic by viz::topic_enabled (visualize.json
    // modules.<module>.<key>, hot-reload on query). ----
    foxglove_viz::DataPublisher<double, double, double, bool, int64_t>::Ptr tracker_state_pub_;
    foxglove_viz::DataPublisher<double, double, double>::Ptr tracker_pos_pub_;
    foxglove_viz::EntityPublisher::Ptr car_scene_pub_;
    bool scene_visible_ = false;
    std::chrono::steady_clock::time_point last_scene_pub_{};

    // ---- PnP observability publishers ("pnp" module, default off) ----
    // /pnp_armor: per-frame PnP solution curves for every solved armor
    // (camera-frame xyz + distance + camera-frame yaw + odom-frame xyz).
    foxglove_viz::DataPublisher<std::vector<double>, std::vector<double>, std::vector<double>,
                                std::vector<double>, std::vector<double>, std::vector<double>,
                                std::vector<double>, std::vector<double>>::Ptr pnp_armor_pub_;
    // /pnp_reproj: refineYaw reprojection error before/after the yaw search.
    foxglove_viz::DataPublisher<std::vector<double>, std::vector<double>>::Ptr pnp_reproj_pub_;
    // /scene_pnp_raw: raw odom-frame PnP armor observations (pre-filter), cyan
    // spheres — cleared when a frame has zero armors (ghost-free, §4.3).
    foxglove_viz::EntityPublisher::Ptr pnp_raw_scene_pub_;
    bool pnp_raw_scene_visible_ = false;
    std::chrono::steady_clock::time_point last_pnp_raw_scene_pub_{};
    // /rune_pnp_pose: legacy rune solver curves (power_rune branch excluded —
    // that engine publishes its own topics).
    foxglove_viz::DataPublisher<double, double, double, double, double, double, bool,
                                bool>::Ptr rune_pnp_pub_;

    // ---- rune enable edge (T11): mode transition triggers solver reset ----
    bool rune_active_ = false;

    // ---- power_rune engine (rune_engine=="power_rune", plan integrate-power-rune T3) ----
    bool rune_power_ = false;                                    // branch switch (declare-time)
    Eigen::Matrix3d rune_gimbal_bias_ = Eigen::Matrix3d::Identity();  // G_R_G_true -> buildRuneTfTree
    tracker_manager::PowerRuneBigLatch is_big_rune_;             // is_big latch (D3, no window count)
    bool rune_power_logged_ = false;                             // first-entry branch log (manual-QA probe)

    // ---- rate-limited logging ----
    std::chrono::steady_clock::time_point last_sync_log_{};
    timetool::Timestamp last_record_timestamp_{};
    bool have_record_timestamp_ = false;
    std::chrono::steady_clock::time_point last_pnp_warn_{};
    std::uint64_t process_cycles_ = 0;
    std::uint64_t rune_cycles_ = 0;
};

}  // namespace app_plugin
