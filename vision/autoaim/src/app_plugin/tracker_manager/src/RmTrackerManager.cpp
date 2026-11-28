// RmTrackerManager plugin — nn_front -> EKF/UKF tracker -> track (T6).
//
// Behavior map (rm_vision parity):
//   openvino_detector_node.cpp openvinoDetectCallback  -> PnP per armor
//     (mono_measure_tool seam, moved here because nn_front carries 2D
//      keypoints only) + armor number/type/dist-to-center fill
//   rm_serial_driver.cpp:330-340                        -> odom->gimbal from the
//     ecs_data snapshot (G10 approved tf2->snapshot deviation)
//   armor_tracker tracker_node.cpp armorsCallback       -> TrackerNodeCore
//   auto_aim_interfaces Target.msg                      -> tracker_mapping

#include "tracker_manager/RmTrackerManager.hpp"

#include <cmath>
#include <algorithm>
#include <filesystem>
#include <stdexcept>
#include <utility>
#include <vector>

#include <opencv2/imgproc.hpp>

#include "class_loader.hpp"
#include "common/paths.hpp"
#include "common/time.hpp"
#include "time/time.hpp"
#include "tracker_manager/rune_tf_adapter.hpp"
#include "tracker_manager/tracker_mapping.hpp"
#include "type/ControlSignal.hpp"
#include "switch_config/switch_config.hpp"
#include "shm_link/shm_config.hpp"

#include "power_rune_interface.hpp"

#include "foxglove_viz/foxglove_viz.hpp"

namespace
{

// <repo root> as seen from the running executable — resolved via the shared
// common/paths.hpp (common::executableRoot); output/app and output/<test
// binaries> both resolve to the repository root, so relative entries in
// TrackerManager.json anchor exactly like runtime_config.json.

// Optional double read from a mapping node (G_R_G_true calibration angles):
// absent key -> fallback (identity). Mirrors upstream track.json semantics
// where a missing calibration angle means "no bias".
double readOptionalAngleDeg(const cv::FileNode & node, const char * key)
{
    const cv::FileNode child = node[key];
    if (child.empty())
        return 0.0;
    double value = 0.0;
    child >> value;
    return value;
}

// Lazy foxglove publisher creation — the one pattern every topic site in
// process() shares (pre-approved fold of the 7 duplicated inline
// `if (!pub && viz::topic_enabled(...)) pub = ...create...;` blocks).
// Semantics identical to the inline blocks: created once and cached,
// creation gated by the visualize.json modules switch (hot-reload).
template <typename PublisherPtr, typename Factory>
void ensureFoxglovePublisher(PublisherPtr & pub, const char * module, const char * key,
                             Factory && factory)
{
    if (!pub && foxglove_viz::viz::topic_enabled(module, key))
        pub = factory();
}

}  // namespace

namespace app_plugin
{

RmTrackerManager::~RmTrackerManager()
{
    if (estimator_recorder_)
        estimator_recorder_->close();
}

void RmTrackerManager::declare(app::Context & context)
{
    // Endpoint override (topic-ledger names; the base class default-topic
    // declarations are fully replaced — SingleCameraManager override precedent).
    context.declare_input_buffer<InputFrameWithNNResults>(this, plugin_topics::kNnFront);
    context.declare_output_buffer<TrackResult>(this, plugin_topics::kTrack);
    context.declare_input_channel<ControlSignal>(this, plugin_topics::kControl);
    // HARD RULE (G1): kNnRear must never appear above — rear detections go
    // straight to PlannerControl, never into this tracker.

    // Config parse + validate + algorithm assembly in declare() (fail-fast,
    // main thread, before any scheduling thread starts — README §1).
    const std::filesystem::path root = common::executableRoot();
    config_ = tracker_manager::loadTrackerConfig(root / "config" / "plugins" /
                                                 "TrackerManager.json", root);

    config_.estimator_record.enabled =
        switch_cfg::switch_enabled("estimator_record", "enable");
    estimator_recorder_ =
        std::make_unique<tracker_manager::EstimatorRecorder>(config_.estimator_record);
    if (config_.estimator_record.enabled)
    {
        if (estimator_recorder_->active())
            LOG(INFO) << "[TrackerManager] estimator recording enabled: root="
                      << config_.estimator_record.path.string()
                      << " max_total_gib="
                      << (static_cast<double>(config_.estimator_record.max_total_bytes) /
                          (1024.0 * 1024.0 * 1024.0));
        else
            LOG(WARNING) << "[TrackerManager] estimator recording requested but inactive "
                            "(disk limit, free space, or writer initialization)";
    }

    rune_power_ = (config_.rune_engine == "power_rune");

    if (rune_power_)
    {
        // power_rune config guard (G8 fail-fast): the vendored ReJson /
        // PnPVariable chain reads config/power_rune.json silently — a missing
        // file or a zero/garbage camera.cam yields silent junk PnP. Explicit
        // gate here (plan T3): file exists AND camera.cam is finite non-zero,
        // else clean startup abort.
        const std::filesystem::path power_rune_json =
            root / "config" / "power_rune.json";
        if (!std::filesystem::is_regular_file(power_rune_json))
            throw std::runtime_error(
                "TrackerManager: rune_engine=power_rune but config/power_rune.json is missing");

        cv::FileStorage prfs(power_rune_json.string(), cv::FileStorage::READ);
        if (!prfs.isOpened())
            throw std::runtime_error(
                "TrackerManager: cannot open config/power_rune.json");
        const cv::FileNode cam_node = prfs["camera"]["cam"];
        if (cam_node.empty())
            throw std::runtime_error(
                "TrackerManager: config/power_rune.json missing camera.cam");
        cv::Mat cam;
        cam_node >> cam;
        if (cam.empty() || cam.rows != 3 || cam.cols != 3)
            throw std::runtime_error(
                "TrackerManager: config/power_rune.json camera.cam must be 3x3");
        if (cam.type() != CV_64F)
            cam.convertTo(cam, CV_64F);
        for (int r = 0; r < 3; ++r)
            for (int c = 0; c < 3; ++c)
                if (!std::isfinite(cam.at<double>(r, c)))
                    throw std::runtime_error(
                        "TrackerManager: config/power_rune.json camera.cam has a non-finite entry");
        if (cam.at<double>(0, 0) == 0.0 || cam.at<double>(1, 1) == 0.0)
            throw std::runtime_error(
                "TrackerManager: config/power_rune.json camera.cam focal length is zero");

        // gimbal_bias calibration (upstream G_R_G_true): identity seed, on-robot
        // calibration writes the real value. Upstream reference value lives in
        // RP-26Rune track.json (X_rotation_angle = -0.69).
        const cv::FileNode grg = prfs["G_R_G_true"];
        if (grg.empty() || !grg.isMap())
        {
            rune_gimbal_bias_ = Eigen::Matrix3d::Identity();
            LOG(INFO) << "[TrackerManager] power_rune: G_R_G_true missing — gimbal_bias = identity";
        }
        else
        {
            const double y_deg = readOptionalAngleDeg(grg, "Y_rotation_angle");
            const double x_deg = readOptionalAngleDeg(grg, "X_rotation_angle");
            rune_gimbal_bias_ = tracker_manager::makeGimbalBias(y_deg, x_deg);
        }
    }

    // Intrinsics fail-fast too (PnP depends on them).
    const tracker_manager::CameraInfo cam =
        tracker_manager::loadCameraInfoYaml(config_.camera_info_path);
    if (cam.camera_matrix.rows != 3 || cam.camera_matrix.cols != 3)
        throw std::runtime_error("TrackerManager: camera_matrix must be 3x3");

    pnp_ = std::make_unique<tracker_manager::ArmorPnPSolver>(cam.camera_matrix, cam.dist_coeffs);
    // Manual target select (0x5A bit3-5) on/off: switches.json
    // modules.target_select.enable (Sentry: 0).
    config_.node.target_select_enable = switch_cfg::switch_enabled("target_select", "enable");
    LOG(INFO) << "[TrackerManager] target_select="
              << (config_.node.target_select_enable ? "enabled" : "disabled")
              << " lock_timeout=" << config_.node.target_select_lock_timeout
              << " pending_timeout=" << config_.node.target_select_pending_timeout;
    core_ = std::make_unique<tracker_manager::TrackerNodeCore>(config_.node);
    rune_solver_ = std::make_unique<tracker_manager::RuneSolver>(
        config_.rune, cam.camera_matrix, cam.dist_coeffs);
    // Ballistics compensator for the prediction horizon (rune_solver_node.cpp
    // timerCallback: flying_time = getFlyingTime(cur_pos)). Values driven by the
    // TrackerManager.json rune block (bullet_speed=28, gravity=9.8,
    // resistance=0.01 — authoritative single source, MUST NOT change, plan T11).
    // NOTE: always ResistanceCompensator — rune.compensator_type "ideal" is a
    // documented silent no-op (see tracker_config.cpp).
    rune_compensator_ = std::make_unique<rune::ResistanceCompensator>();
    rune_compensator_->velocity = config_.rune.bullet_speed;
    rune_compensator_->gravity = config_.rune.gravity;
    rune_compensator_->resistance = config_.rune.resistance;

    LOG(INFO) << "[TrackerManager] declare OK: filter=" << config_.node.filter_type
              << " match_dist=" << config_.node.max_match_distance
              << " match_yaw=" << config_.node.max_match_yaw_diff
              << " dz_lpf_alpha=" << config_.node.dz_lpf_alpha
              << " dz_max_step=" << config_.node.dz_max_step
              << " extrinsics xyz=[" << config_.extrinsics.xyz.x() << ", "
              << config_.extrinsics.xyz.y() << ", " << config_.extrinsics.xyz.z() << "]"
              << " rpy=[" << config_.extrinsics.rpy.x() << ", " << config_.extrinsics.rpy.y()
              << ", " << config_.extrinsics.rpy.z() << "]";
}

void RmTrackerManager::process(const app::Context & context)
{
    // G8 #3: nothing may escape process() (scheduler threads are bare while(true)).
    try
    {
        ensureEndpoints(context);
        ensureTrackerPublishers();

        // Single blocking wait per round (G13): one nn_front frame.
        InputFrameWithNNResults frame = nn_input_->wait_pop();
        const auto & input = frame.input_frame;

        // Shm decoder in use: attitude interpolated at the image timestamp
        // replaces the camera-packed ecs snapshot (yaw/pitch/roll only).
        const bool frame_usable = applyShmAttitude(frame);

        // Non-blocking control poll + rate-limited sync log. Returns this
        // round's steady-clock stamp (single read, reused by the PnP WARN
        // rate-limit inside solvePerArmorPnp).
        const auto now = pollControlSignal(frame);
        if (!frame_usable)
            return;  // bridge link dead: the reset signal above was applied, skip tracking

        // ---- odom->camera chain from the ecs snapshot (per frame) ----
        const tracker_manager::CameraExtrinsics & ext = config_.extrinsics;
        const transform_tools::TF odom_T_camera = buildTfChain(input.ecs_data, ext);
        const Eigen::Matrix3d odom_R_camera = odom_T_camera.get_rotation();
        const AimMode mode = input.ecs_data.mode;

        // G19: rune branch is mode-gated FIRST — AutoAim runs zero rune code.
        if (rune::isRuneMode(mode))
        {
            if (rune_power_)
            {
                processPowerRunePath(frame, mode);
                return;
            }
            processLegacyRunePath(frame, mode, ext, odom_T_camera);
            return;
        }

        resetRuneState();

        const PnpFrameResult pnp =
            solvePerArmorPnp(frame, odom_T_camera, odom_R_camera, now);
        publishPnpCurves(pnp);
        publishRawPnpScene(pnp.armors);

        const tracker_manager::TargetSnapshot snapshot =
            runTrackerCore(pnp.armors, frame, ext);
        publishTrackerState(snapshot);
        buildAndPublishCarScene(snapshot);
        logCycleStats(snapshot);
    }
    catch (const std::exception & e)
    {
        LOG(WARNING) << "[TrackerManager] exception in process() (suppressed): " << e.what();
    }
    catch (...)
    {
        LOG(WARNING) << "[TrackerManager] unknown exception in process() (suppressed)";
    }
}

void RmTrackerManager::ensureEndpoints(const app::Context & context)
{
    // Lazy endpoint member cache (Publisher/Subscriber hold channel refs).
    if (!nn_input_)
    {
        nn_input_.emplace(
            context.get_buffer_subscriber<InputFrameWithNNResults>(this, plugin_topics::kNnFront));
        track_output_.emplace(
            context.get_buffer_publisher<TrackResult>(this, plugin_topics::kTrack));
        control_sub_.emplace(
            context.get_channel_subscriber<ControlSignal>(this, plugin_topics::kControl));
    }
}

void RmTrackerManager::ensureTrackerPublishers()
{
    // Foxglove publishers: created once and cached (never per-frame —
    // foxglove_viz README §5.1); each is gated by its visualize.json
    // modules switch (viz::topic_enabled, hot-reload). First call lazily
    // constructs the global FoxgloveServer (0.0.0.0:8765).
    ensureFoxglovePublisher(tracker_state_pub_, "tracker", "state", [] {
        return foxglove_viz::global_foxglove_server()
            .create_publisher<double, double, double, bool, int64_t>(
                "/tracker_state",
                {"yaw", "v_yaw", "nis", "tracking", "armors_num"});
    });
    ensureFoxglovePublisher(tracker_pos_pub_, "tracker", "pos", [] {
        return foxglove_viz::global_foxglove_server()
            .create_publisher<double, double, double>("/tracker_pos", {"xc", "yc", "za"});
    });
    ensureFoxglovePublisher(car_scene_pub_, "tracker", "scene", [] {
        return foxglove_viz::global_foxglove_server().create_entity_publisher(
            "/scene_track", "odom", "car_model");
    });
}

bool RmTrackerManager::applyShmAttitude(InputFrameWithNNResults & frame)
{
    if (!attitude_source_)
    {
        if (!shm_link::shm_decoder_active())
            return true;  // serial/mock decoder: keep the legacy snapshot path
        attitude_source_ = std::make_unique<shm_link::AttitudeSource>(
            shm_link::load_shm_link_config(shm_link::default_shm_link_config_path()));
        LOG(INFO) << "[TrackerManager] ShmReceiveDecoder detected: using image-time attitude "
                     "interpolation";
    }

    auto & ecs = frame.input_frame.ecs_data;
    const auto image_ns = static_cast<std::uint64_t>(
        std::chrono::duration_cast<std::chrono::nanoseconds>(
            frame.input_frame.timestamp.time_since_epoch()).count());
    const auto result = attitude_source_->lookup(image_ns);

    bool usable = true;
    if (!result.region_alive)
    {
        usable = false;
    }
    else if (result.interp.usable())
    {
        ecs.yaw = result.interp.yaw;
        ecs.pitch = result.interp.pitch;
        ecs.roll = result.interp.roll;
        // Keep the sync-error log meaningful: the pose now belongs to the lookup time.
        ecs.timestamp = timetool::Timestamp(std::chrono::duration_cast<
            std::chrono::system_clock::duration>(std::chrono::nanoseconds(result.interp.lookup_ns)));
    }
    // else: image time outside the ring (stale) -> keep the legacy snapshot.

    const auto now = std::chrono::steady_clock::now();
    if (now - last_attitude_log_ >= std::chrono::milliseconds(1000))
    {
        last_attitude_log_ = now;
        const auto & st = attitude_source_->stats();
        LOG(INFO) << "[TrackerManager] attitude interp: ok=" << st.ok
                  << " extrapolated=" << st.extrapolated << " too_new=" << st.too_new
                  << " too_old=" << st.too_old << " empty=" << st.empty << " link_dead=" << st.dead
                  << " newest_minus_image_ms=" << attitude_source_->newest_minus_image_ms(image_ns);
        if (!result.region_alive || !result.interp.usable())
            LOG(WARNING) << "[TrackerManager] attitude not interpolated"
                         << (result.region_alive ? " (image time outside ring, legacy snapshot used)"
                                                 : " (bridge link dead, frame skipped)");
    }
    return usable;
}

std::chrono::steady_clock::time_point RmTrackerManager::pollControlSignal(
    const InputFrameWithNNResults & frame)
{
    const auto & input = frame.input_frame;

    // Non-blocking control poll: reset_tracker -> tracker reset
    // (0x5A bit semantics, ReceiveDecoder publishes on kControl).
    if (const auto signal = control_sub_->try_get_new())
        core_->apply_control(*signal);

    // Sync-error observability (G10): frame stamp vs the ecs snapshot the
    // camera packed with the frame. Rate-limited INFO for on-robot tuning.
    const auto now = std::chrono::steady_clock::now();
    if (now - last_sync_log_ >= std::chrono::milliseconds(1000))
    {
        LOG(INFO) << "[TrackerManager] frame-ecs sync error: "
                  << timetool::minus_ms(input.timestamp, input.ecs_data.timestamp) << " ms";
        last_sync_log_ = now;
    }
    return now;
}

transform_tools::TF RmTrackerManager::buildTfChain(
    const ECSData & ecs_data, const tracker_manager::CameraExtrinsics & ext)
{
    return tracker_manager::makeOdomToCamera(ecs_data, ext);
}

void RmTrackerManager::processPowerRunePath(const InputFrameWithNNResults & frame,
                                            AimMode mode)
{
    const auto & input = frame.input_frame;

    // ---- power_rune engine path (rune_engine=="power_rune") ----
    // Thread contract (plan topology 线程契约): the vendored process
    // hook below is invoked ONLY from this plugin's process thread.
    // The vendored lib holds single-instance global state
    // (power_rune_interface.cpp static singleton), so exactly one rune
    // chain is active at a time — the rune_engine switch guarantees it.
    if (!rune_power_logged_)
    {
        LOG(INFO) << "[TrackerManager] rune_engine=power_rune active";
        rune_power_logged_ = true;
    }

    // nn_front publishes RGB8; power_rune's color-differential reads
    // BGR (red = bgr[2]-bgr[0]) — convert or red/blue invert.
    cv::Mat bgr;
    cv::cvtColor(input.img, bgr, cv::COLOR_RGB2BGR);

    // is_big latch (approved deviation D3, no window count): any
    // id==2 detection this frame latches true; held until rune mode
    // exits (reset below in the non-rune path). State machine lives
    // in tracker_manager::PowerRuneBigLatch (power_rune_adapt.hpp).
    bool saw_class2 = false;
    for (const NNRuneInfo & d : frame.nn_rune_infos)
    {
        if (d.class_id == 2)
        {
            saw_class2 = true;
            break;
        }
    }
    is_big_rune_.onFrame(saw_class2);

    power_rune::RuneInput rune_input;
    rune_input.is_big_rune = is_big_rune_.value();
    rune_input.ori_mat = bgr;
    rune_input.tf_tree =
        tracker_manager::buildRuneTfTree(input.ecs_data, rune_gimbal_bias_);
    rune_input.timestamp = input.timestamp;
    rune_input.cd_my_color = static_cast<int>(input.ecs_data.enemy_color); // cd_my_color 直接消费敌方色（0=红/1=蓝，无反相；power_rune 0→RED 直接映射）
    rune_input.nn_rune_infos.reserve(frame.nn_rune_infos.size());
    for (const NNRuneInfo & detection : frame.nn_rune_infos)
    {
        // class 映射 + 模式过滤 (NNDetector.cpp:143-153
        // map_class_for_mode) — extracted to
        // tracker_manager::mapRuneClassForPowerRune.
        const std::optional<int> mapped =
            tracker_manager::mapRuneClassForPowerRune(detection.class_id,
                                                     is_big_rune_.value());
        if (!mapped.has_value())
            continue;

        power_rune::RuneInput::NNRuneInfo converted;
        converted.top = detection.top;
        converted.left = detection.left;
        converted.right = detection.right;
        converted.bottom = detection.bottom;
        converted.point_R = detection.point_R;
        converted.class_id = *mapped;
        rune_input.nn_rune_infos.emplace_back(converted);
    }

    // G8: exactly ONE call site, nothing may escape process().
    try
    {
        power_rune::process_power_rune(rune_input);
    }
    catch (const std::exception & e)
    {
        LOG(WARNING) << "[TrackerManager] power_rune process failed (suppressed): "
                     << e.what();
    }
    catch (...)
    {
        LOG(WARNING) << "[TrackerManager] power_rune process failed (unknown, suppressed)";
    }

    // Skip ALL RuneSolver calls; the fire path reads get_rune_data,
    // not RuneResult.state (PlannerControl comment). Publish kTrack
    // as usual.
    TrackResult result;
    result.timestamp = input.timestamp;
    result.mode = mode;
    result.tf_tree =
        tracker_manager::buildRuneTfTree(input.ecs_data, rune_gimbal_bias_);
    result.rune.state.setZero();
    result.rune.is_big = is_big_rune_.value();
    result.rune.is_tracking = false;
    track_output_->push(std::move(result));
}

void RmTrackerManager::processLegacyRunePath(const InputFrameWithNNResults & frame,
                                             AimMode mode,
                                             const tracker_manager::CameraExtrinsics & ext,
                                             const transform_tools::TF & odom_T_camera)
{
    const auto & input = frame.input_frame;

    // ---- legacy path (rune_engine=="legacy") — byte-identical ----
    if (!rune_active_)
    {
        rune_solver_->reset();
        rune_active_ = true;
    }

    const Eigen::Matrix4d T_odom_2_camera = odom_T_camera.get_transfer().matrix();

    tracker_manager::RuneSolver::RuneTargetInput target;
    target.is_lost = frame.nn_rune_infos.empty();
    target.is_big_rune = false;  // rm_vision never sets is_big_rune (auto_type_determined)
    target.timestamp_sec = common::toEpochSeconds(input.timestamp);
    if (!target.is_lost)
    {
        const NNRuneInfo & r = frame.nn_rune_infos.front();
        target.pts[0] = cv::Point2f(r.point_R);  // r_center
        target.pts[1] = cv::Point2f(r.left);     // bottom_left
        target.pts[2] = cv::Point2f(r.top);      // top_left
        target.pts[3] = cv::Point2f(r.right);    // top_right
        target.pts[4] = cv::Point2f(r.bottom);   // bottom_right
    }

    if (rune_solver_->tracker_state == tracker_manager::RuneSolver::LOST)
        rune_solver_->init(target, T_odom_2_camera);
    else
        rune_solver_->update(target, T_odom_2_camera);

    TrackResult result;
    result.timestamp = input.timestamp;
    result.mode = mode;
    result.tf_tree = tracker_manager::makeTfTree(input.ecs_data, ext);
    result.rune.state = rune_solver_->getState();  // EKF center [x,y,z,yaw]
    result.rune.is_big = rune_solver_->isBig();
    result.rune.is_tracking =
        (rune_solver_->tracker_state == tracker_manager::RuneSolver::TRACKING);
    if (result.rune.is_tracking)
    {
        // Prediction horizon (rune_solver_node.cpp:174-178 parity):
        // flying_time from the current rune position, then predict the
        // rotating-blade aim point at now + predict_offset + flying_time.
        // predict_offset = 0.0 (node_params.yaml rune_solver predict_time).
        const double flying_time =
            rune_compensator_->getFlyingTime(rune_solver_->getTargetPosition(0));
        const double pred_time = common::toEpochSeconds(input.timestamp) + flying_time;
        Eigen::Vector3d pred_pos = Eigen::Vector3d::Zero();
        rune_solver_->predictTarget(pred_pos, pred_time);
        result.rune.state.head(3) = pred_pos;  // aim point (odom) for PlannerControl
    }

    // /rune_pnp_pose — legacy rune solver curves (EKF center, yaw,
    // distance, blade angle, tracking state). power_rune engine is
    // excluded: it publishes its own topic set.
    ensureFoxglovePublisher(rune_pnp_pub_, "pnp", "rune_pose", [] {
        return foxglove_viz::global_foxglove_server()
            .create_publisher<double, double, double, double, double,
                             double, bool, bool>(
                "/rune_pnp_pose",
                {"cx", "cy", "cz", "yaw", "distance", "cur_angle",
                 "tracking", "is_big"});
    });
    if (rune_pnp_pub_)
    {
        const Eigen::Vector3d rune_center = rune_solver_->getCenterPosition();
        rune_pnp_pub_->publish(
            rune_center.x(), rune_center.y(), rune_center.z(),
            rune_solver_->getState()(3), rune_center.norm(),
            rune_solver_->getCurAngle(), result.rune.is_tracking,
            rune_solver_->isBig());
    }

    track_output_->push(std::move(result));

    ++rune_cycles_;
    if (rune_cycles_ == 1 || rune_cycles_ % 100 == 0)
        LOG(INFO) << "[TrackerManager] rune frame #" << rune_cycles_
                  << " tracking=" << (result.rune.is_tracking ? 1 : 0)
                  << " is_big=" << (result.rune.is_big ? 1 : 0)
                  << " state=[" << result.rune.state.transpose() << "]";
}

void RmTrackerManager::resetRuneState()
{
    if (rune_active_)
    {
        rune_solver_->reset();
        rune_active_ = false;
    }
    is_big_rune_.reset();  // is_big latch reset on rune-mode exit (D3)
}

RmTrackerManager::PnpFrameResult RmTrackerManager::solvePerArmorPnp(
    const InputFrameWithNNResults & frame,
    const transform_tools::TF & odom_T_camera,
    const Eigen::Matrix3d & odom_R_camera,
    const std::chrono::steady_clock::time_point now)
{
    const auto & input = frame.input_frame;

    // ---- NN armors -> odom-frame Armors (PnP seam + chain) ----
    // Per-frame PnP observability buffers (published after the loop when
    // the corresponding "pnp" visualize switch is on; one entry per
    // successfully solved armor).
    std::vector<double> pnp_cam_x, pnp_cam_y, pnp_cam_z;
    std::vector<double> pnp_distance, pnp_yaw_deg;
    std::vector<double> pnp_odom_x, pnp_odom_y, pnp_odom_z;
    std::vector<double> pnp_init_err, pnp_final_err;

    rm_auto_aim::Armors armors;
    armors.timestamp = input.timestamp;
    for (const auto & nn : frame.nn_armor_infos)
    {
        if (nn.end_points.size() != 4 || nn.num < 0 ||
            nn.num >= tracker_manager::kArmorNameCount)
            continue;  // malformed detection — skip silently (parity: never
                       // reaches the tracker in rm_vision either)

        tracker_manager::CameraPose pose;
        double init_err_px = 0.0, final_err_px = 0.0;
        if (!pnp_->calcArmorPose(
                nn.end_points, nn.size == 1, pose, &init_err_px, &final_err_px))
        {
            // openvino_detector_node parity: "Calc target failed." -> skip
            // armor; WARN rate-limited to 1 Hz (G8 logging contract).
            if (now - last_pnp_warn_ >= std::chrono::milliseconds(1000))
            {
                LOG(WARNING) << "[TrackerManager] Calc target failed (PnP)";
                last_pnp_warn_ = now;
            }
            continue;
        }

        rm_auto_aim::Armor armor;
        armor.number = tracker_manager::kArmorNames[nn.num];
        armor.type = (nn.size == 1) ? "large" : "small";
        armor.position = odom_T_camera * pose.position;
        armor.orientation =
            Eigen::Quaterniond(odom_R_camera * pose.orientation.toRotationMatrix());
        armor.distance_to_image_center = pnp_->distanceToImageCenter(nn.end_points);
        armors.armors.push_back(std::move(armor));

        // Camera-frame yaw from the pose quaternion (ZYX Euler extraction).
        const Eigen::Quaterniond & q = pose.orientation;
        const double cam_yaw = std::atan2(2.0 * (q.w() * q.z() + q.x() * q.y()),
                                          1.0 - 2.0 * (q.y() * q.y() + q.z() * q.z()));
        pnp_cam_x.push_back(pose.position.x());
        pnp_cam_y.push_back(pose.position.y());
        pnp_cam_z.push_back(pose.position.z());
        pnp_distance.push_back(pose.position.norm());
        pnp_yaw_deg.push_back(cam_yaw * 180.0 / M_PI);
        pnp_odom_x.push_back(armor.position.x());
        pnp_odom_y.push_back(armor.position.y());
        pnp_odom_z.push_back(armor.position.z());
        pnp_init_err.push_back(init_err_px);
        pnp_final_err.push_back(final_err_px);
    }

    PnpFrameResult solved;
    solved.armors = std::move(armors);
    solved.pnp_cam_x = std::move(pnp_cam_x);
    solved.pnp_cam_y = std::move(pnp_cam_y);
    solved.pnp_cam_z = std::move(pnp_cam_z);
    solved.pnp_distance = std::move(pnp_distance);
    solved.pnp_yaw_deg = std::move(pnp_yaw_deg);
    solved.pnp_odom_x = std::move(pnp_odom_x);
    solved.pnp_odom_y = std::move(pnp_odom_y);
    solved.pnp_odom_z = std::move(pnp_odom_z);
    solved.pnp_init_err = std::move(pnp_init_err);
    solved.pnp_final_err = std::move(pnp_final_err);
    return solved;
}

void RmTrackerManager::publishPnpCurves(const PnpFrameResult & pnp)
{
    // /pnp_armor — PnP solution curves for every solved armor this frame
    // (empty vectors on armor-less frames keep the topic flowing).
    ensureFoxglovePublisher(pnp_armor_pub_, "pnp", "armor_pose", [] {
        return foxglove_viz::global_foxglove_server()
            .create_publisher<std::vector<double>, std::vector<double>,
                              std::vector<double>, std::vector<double>,
                              std::vector<double>, std::vector<double>,
                              std::vector<double>, std::vector<double>>(
                "/pnp_armor",
                {"cam_x", "cam_y", "cam_z", "distance", "yaw_deg",
                 "odom_x", "odom_y", "odom_z"});
    });
    if (pnp_armor_pub_)
    {
        pnp_armor_pub_->publish(pnp.pnp_cam_x, pnp.pnp_cam_y, pnp.pnp_cam_z, pnp.pnp_distance,
                                pnp.pnp_yaw_deg, pnp.pnp_odom_x, pnp.pnp_odom_y,
                                pnp.pnp_odom_z);
    }

    // /pnp_reproj — refineYaw reprojection error, before vs after search.
    ensureFoxglovePublisher(pnp_reproj_pub_, "pnp", "reprojection", [] {
        return foxglove_viz::global_foxglove_server()
            .create_publisher<std::vector<double>, std::vector<double>>(
                "/pnp_reproj", {"init_err_px", "final_err_px"});
    });
    if (pnp_reproj_pub_)
    {
        pnp_reproj_pub_->publish(pnp.pnp_init_err, pnp.pnp_final_err);
    }
}

void RmTrackerManager::publishRawPnpScene(const rm_auto_aim::Armors & armors)
{
    // /scene_pnp_raw — raw odom-frame PnP armor observations (pre-filter),
    // cyan spheres at ~30 Hz; deleted when a frame carries zero armors
    // (ghost-free semantics, aligned with /scene_track target-loss clear).
    ensureFoxglovePublisher(pnp_raw_scene_pub_, "pnp", "scene_raw", [] {
        return foxglove_viz::global_foxglove_server()
            .create_entity_publisher("/scene_pnp_raw", "odom",
                                     "pnp_raw_armors");
    });
    if (pnp_raw_scene_pub_)
    {
        const auto pnp_scene_now = std::chrono::steady_clock::now();
        if (!armors.armors.empty())
        {
            if (pnp_scene_now - last_pnp_raw_scene_pub_ >= std::chrono::milliseconds(33))
            {
                last_pnp_raw_scene_pub_ = pnp_scene_now;

                foxglove::schemas::SceneEntity pnp_entity;
                for (const auto & raw_armor : armors.armors)
                {
                    foxglove::schemas::SpherePrimitive sphere;
                    foxglove::schemas::Pose sphere_pose;
                    sphere_pose.position = {.x = raw_armor.position.x(),
                                            .y = raw_armor.position.y(),
                                            .z = raw_armor.position.z()};
                    sphere.pose = sphere_pose;
                    sphere.size = {.x = 0.06, .y = 0.06, .z = 0.06};
                    sphere.color = {.r = 0.0, .g = 1.0, .b = 1.0, .a = 0.9};
                    pnp_entity.spheres.push_back(sphere);
                }

                pnp_raw_scene_pub_->publish_entity(std::move(pnp_entity));
                pnp_raw_scene_visible_ = true;
            }
        }
        else if (pnp_raw_scene_visible_)
        {
            pnp_raw_scene_pub_->delete_entity();
            pnp_raw_scene_visible_ = false;
        }
    }
}

tracker_manager::TargetSnapshot RmTrackerManager::runTrackerCore(
    const rm_auto_aim::Armors & armors,
    const InputFrameWithNNResults & frame,
    const tracker_manager::CameraExtrinsics & ext)
{
    // ---- tracker core (armorsCallback parity) + 12D mapping ----
    // ecs yaw = gimbal azimuth in odom: reference direction for manual
    // left/right select when nothing is tracked.
    const tracker_manager::TargetSnapshot snapshot =
        core_->process(armors, frame.input_frame.ecs_data.yaw);
    if (estimator_recorder_ && estimator_recorder_->active())
    {
        tracker_manager::EstimatorRecord record;
        record.timestamp_ns = timetool::to_epoch_nanoseconds(frame.input_frame.timestamp);
        record.measurement_valid = armors.armors.empty() ? 0 : 1;
        for (int i = 0; i < 4 && i < core_->tracker().measurement.size(); ++i)
            record.measurement[static_cast<std::size_t>(i)] =
                static_cast<float>(core_->tracker().measurement(i));
        for (int i = 0; i < 12 && i < snapshot.state.size(); ++i)
            record.posterior_state[static_cast<std::size_t>(i)] =
                static_cast<float>(snapshot.state(i));
        record.nis = static_cast<float>(core_->tracker().filterGetLastNIS());
        record.tracking = snapshot.tracking ? 1 : 0;
        record.tracker_state = static_cast<std::uint8_t>(core_->tracker().tracker_state);
        if (have_record_timestamp_)
            record.dt = static_cast<float>(std::max(
                0.0, timetool::minus<std::chrono::seconds>(frame.input_frame.timestamp,
                                                            last_record_timestamp_)));
        last_record_timestamp_ = frame.input_frame.timestamp;
        have_record_timestamp_ = true;
        if (core_->tracker().tracker_state == rm_auto_aim::Tracker::TRACKING)
            record.distance = static_cast<float>(core_->tracker().tracked_armor.position.norm());
        estimator_recorder_->push(record);
    }
    TrackResult result = tracker_manager::makeTrackResult(snapshot, frame, ext);
    track_output_->push(std::move(result));
    return snapshot;
}

void RmTrackerManager::publishTrackerState(const tracker_manager::TargetSnapshot & snapshot)
{
    // Publish the tracked-target state (12D state fields that exist in the
    // tracker: yaw/v_yaw from the state vector + last NIS from the filter).
    if (tracker_state_pub_)
    {
        const double yaw = snapshot.state(6);
        const double v_yaw = snapshot.state(7);
        const double nis = core_->tracker().filterGetLastNIS();
        tracker_state_pub_->publish(
            yaw, v_yaw, nis, snapshot.tracking,
            static_cast<int64_t>(snapshot.armors_num));
    }
    if (tracker_pos_pub_)
    {
        tracker_pos_pub_->publish(snapshot.state(0), snapshot.state(2), snapshot.state(4));
    }
}

void RmTrackerManager::buildAndPublishCarScene(const tracker_manager::TargetSnapshot & snapshot)
{
    // ---- 3D car model (odom frame, ~30 Hz): armor plates on the tracked
    // circle (tracked plate red), car-center sphere, velocity arrow, id
    // label. Cleared once when tracking is lost (no ghosting, README §4.3).
    // Model (snapshot.state is re-based on the tracked armor, see
    // toCurrentArmorBasis): armor_i at yaw + i*2pi/N; 4 plates: even r1/z,
    // odd r2/z+dz; 3 plates: r1, z+{0,dz,dz2}[i]; 2 plates: r1/z.
    // Null-guarded publish (creation above is switch-gated; tracking
    // check + 33ms throttle + loss-clear semantics unchanged).
    if (car_scene_pub_)
    {
        const auto scene_now = std::chrono::steady_clock::now();
        if (snapshot.tracking)
        {
            if (scene_now - last_scene_pub_ >= std::chrono::milliseconds(33))
            {
                last_scene_pub_ = scene_now;

                const Eigen::VectorXd & s = snapshot.state;
                const double xc = s(0), yc = s(2), za = s(4);
                const double yaw = s(6), r1 = s(8), r2 = s(9), dz = s(10), dz2 = s(11);
                const int n = std::max(snapshot.armors_num, 2);

                foxglove::schemas::SceneEntity entity;
                for (int i = 0; i < n; ++i)
                {
                    const double a = yaw + i * 2.0 * M_PI / n;
                    double r = r1;
                    double z = za;
                    if (n == 4 && (i % 2) == 1)
                    {
                        r = r2;
                        z = za + dz;
                    }
                    else if (n == 3)
                    {
                        z = za + (i == 1 ? dz : (i == 2 ? dz2 : 0.0));
                    }

                    foxglove::schemas::Pose pose;
                    pose.position = {.x = xc - r * std::cos(a),
                                     .y = yc - r * std::sin(a),
                                     .z = z};
                    const double h = (a + M_PI) * 0.5;
                    pose.orientation = {.x = 0.0, .y = 0.0, .z = std::sin(h), .w = std::cos(h)};

                    foxglove::schemas::CubePrimitive plate;
                    plate.pose = pose;
                    plate.size = {.x = 0.06, .y = 0.23, .z = 0.13};
                    plate.color = (i == 0) ? foxglove::schemas::Color{.r = 1.0, .g = 0.25, .b = 0.1, .a = 1.0}
                                            : foxglove::schemas::Color{.r = 0.25, .g = 0.55, .b = 1.0, .a = 0.9};
                    entity.cubes.push_back(plate);
                }

                foxglove::schemas::SpherePrimitive center;
                foxglove::schemas::Pose center_pose;
                center_pose.position = {.x = xc, .y = yc, .z = za};
                center.pose = center_pose;
                center.size = {.x = 0.12, .y = 0.12, .z = 0.12};
                center.color = {.r = 1.0, .g = 0.85, .b = 0.2, .a = 1.0};
                entity.spheres.push_back(center);

                const double speed = std::hypot(s(1), s(3));
                if (speed > 0.05)
                {
                    const double dir = std::atan2(s(3), s(1));
                    foxglove::schemas::ArrowPrimitive arrow;
                    foxglove::schemas::Pose arrow_pose;
                    arrow_pose.position = {.x = xc, .y = yc, .z = za + 0.18};
                    arrow_pose.orientation = {.x = 0.0, .y = 0.0, .z = std::sin(dir * 0.5), .w = std::cos(dir * 0.5)};
                    arrow.pose = arrow_pose;
                    arrow.shaft_length = std::max(speed * 0.5, 0.1);
                    arrow.shaft_diameter = 0.02;
                    arrow.head_length = 0.06;
                    arrow.head_diameter = 0.05;
                    arrow.color = {.r = 0.3, .g = 0.9, .b = 0.3, .a = 1.0};
                    entity.arrows.push_back(arrow);
                }

                foxglove::schemas::TextPrimitive label;
                foxglove::schemas::Pose label_pose;
                label_pose.position = {.x = xc, .y = yc, .z = za + 0.4};
                label.pose = label_pose;
                label.billboard = true;
                label.font_size = 0.15;
                label.color = {.r = 1.0, .g = 1.0, .b = 1.0, .a = 1.0};
                label.text = snapshot.id + "  v_yaw=" + std::to_string(s(7)).substr(0, 5);
                entity.texts.push_back(label);

                car_scene_pub_->publish_entity(std::move(entity));
                scene_visible_ = true;
            }
        }
        else if (scene_visible_)
        {
            car_scene_pub_->delete_entity();
            scene_visible_ = false;
        }
    }
}

void RmTrackerManager::logCycleStats(const tracker_manager::TargetSnapshot & snapshot)
{
    ++process_cycles_;
    if (process_cycles_ == 1 || process_cycles_ % 100 == 0)
        LOG(INFO) << "[TrackerManager] processed " << process_cycles_
                  << " frames, tracking=" << (snapshot.tracking ? 1 : 0)
                  << " id='" << snapshot.id << "' armors_num=" << snapshot.armors_num;
}

}  // namespace app_plugin

REGISTER_PLUGIN("TrackerManager", app_plugin::RmTrackerManager)
