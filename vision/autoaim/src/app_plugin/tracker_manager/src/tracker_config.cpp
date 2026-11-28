// tracker_config — JSON parse + validate (declare() fail-fast).

#include "tracker_manager/tracker_config.hpp"

#include <stdexcept>
#include <string>
#include <vector>
#include <algorithm>

#include <glog/logging.h>

#include "common/json.hpp"
#include "json/ReJson.hpp"

namespace tracker_manager
{
namespace
{

// Required xyz/rpy triple (URDF semantics).
Eigen::Vector3d readVec3(const cv::FileNode & node, const char * key, const char * parent)
{
    const cv::FileNode child = node[key];
    if (child.empty() || !child.isSeq() || child.size() != 3)
        throw std::runtime_error(std::string("TrackerManager: '") + parent + "." + key +
                                 "' must be a 3-element sequence");
    std::vector<double> v(3);
    for (int i = 0; i < 3; ++i)
        child[i] >> v[static_cast<size_t>(i)];
    return Eigen::Vector3d(v[0], v[1], v[2]);
}

}  // namespace

TrackerConfig loadTrackerConfig(const std::filesystem::path & json_path,
                                const std::filesystem::path & executable_root)
{
    ReJson rej(json_path);
    if (!rej.config_.isOpened())
        throw std::runtime_error("TrackerManager: cannot open config " + json_path.string());
    cv::FileStorage & fs = rej.config_;

    TrackerConfig config;

    // --- identity / IO ------------------------------------------------------
    config.target_frame = common::readRequired<std::string>(fs, "target_frame", "TrackerManager");
    if (config.target_frame != "odom")
        throw std::runtime_error("TrackerManager: target_frame must be 'odom' (the "
                                 "ecs-snapshot chain is defined in odom)");
    const std::string camera_info_rel = common::readRequired<std::string>(fs, "camera_info_path", "TrackerManager");
    if (camera_info_rel.empty())
        throw std::runtime_error("TrackerManager: 'camera_info_path' must not be empty");
    config.camera_info_path = executable_root / camera_info_rel;

    // Optional estimator recorder. Recording is opt-in through switches.json;
    // these values only describe the bounded writer when it is enabled.
    const cv::FileNode record = fs["estimator_record"];
    if (!record.empty())
    {
        if (!record.isMap())
            throw std::runtime_error("TrackerManager: 'estimator_record' must be a mapping");
        std::string path = "logs/estimator";
        if (!record["path"].empty()) record["path"] >> path;
        config.estimator_record.path = executable_root / path;
        double max_gib = 50.0, segment_gib = 1.0, min_free_gib = 5.0;
        int queue_size = 4096;
        if (!record["max_total_gib"].empty()) record["max_total_gib"] >> max_gib;
        if (!record["segment_gib"].empty()) record["segment_gib"] >> segment_gib;
        if (!record["min_free_gib"].empty()) record["min_free_gib"] >> min_free_gib;
        if (!record["queue_size"].empty()) record["queue_size"] >> queue_size;
        if (!std::isfinite(max_gib) || !std::isfinite(segment_gib) ||
            !std::isfinite(min_free_gib) || max_gib <= 0.0 || segment_gib <= 0.0 ||
            min_free_gib < 0.0 || queue_size <= 0 || segment_gib > max_gib)
            throw std::runtime_error("TrackerManager: invalid estimator_record limits");
        constexpr double kGiB = 1024.0 * 1024.0 * 1024.0;
        config.estimator_record.max_total_bytes = static_cast<std::uint64_t>(max_gib * kGiB);
        config.estimator_record.segment_bytes = static_cast<std::uint64_t>(segment_gib * kGiB);
        config.estimator_record.min_free_bytes = static_cast<std::uint64_t>(min_free_gib * kGiB);
        config.estimator_record.queue_size = static_cast<std::size_t>(queue_size);
    }

    // --- rune engine selection (plan integrate-power-rune T3) -----------------
    // Optional key, default "legacy". Unknown value falls back to legacy with a
    // WARNING (declare() runs once per process, so a single LOG is "once").
    const cv::FileNode rune_engine_node = fs["rune_engine"];
    if (!rune_engine_node.empty())
    {
        std::string rune_engine;
        rune_engine_node >> rune_engine;
        if (rune_engine != "legacy" && rune_engine != "power_rune")
        {
            LOG(WARNING) << "[TrackerManager] unknown rune_engine='" << rune_engine
                         << "' — falling back to 'legacy'";
        }
        else
        {
            config.rune_engine = rune_engine;
        }
    }

    // --- static extrinsics (gimbal -> camera_optical, URDF semantics) -------
    const cv::FileNode ext = fs["gimbal_to_camera_optical"];
    if (ext.empty() || !ext.isMap())
        throw std::runtime_error("TrackerManager: missing mapping 'gimbal_to_camera_optical'");
    config.extrinsics.xyz = readVec3(ext, "xyz", "gimbal_to_camera_optical");
    config.extrinsics.rpy = readVec3(ext, "rpy", "gimbal_to_camera_optical");

    // --- filter selection ----------------------------------------------------
    config.node.filter_type = common::readRequired<std::string>(fs, "filter_type", "TrackerManager");
    if (config.node.filter_type != "ukf" && config.node.filter_type != "ekf")
        throw std::runtime_error("TrackerManager: 'filter_type' must be \"ukf\" or \"ekf\"");
    config.node.ukf_alpha = common::readRequired<double>(fs, "ukf_alpha", "TrackerManager");
    config.node.ukf_beta = common::readRequired<double>(fs, "ukf_beta", "TrackerManager");
    config.node.ukf_kappa = common::readRequired<double>(fs, "ukf_kappa", "TrackerManager");
    if (config.node.ukf_alpha <= 0.0 || config.node.ukf_alpha > 1.0)
        throw std::runtime_error("TrackerManager: 'ukf_alpha' must be in (0,1]");

    // --- ekf Q / R (with delta_angle scales) ---------------------------------
    const cv::FileNode ekf = fs["ekf"];
    if (ekf.empty() || !ekf.isMap())
        throw std::runtime_error("TrackerManager: missing mapping 'ekf'");
    config.node.s2qxyz = common::readRequired<double>(ekf, "sigma2_q_xyz", "ekf", "TrackerManager");
    config.node.s2qyaw = common::readRequired<double>(ekf, "sigma2_q_yaw", "ekf", "TrackerManager");
    config.node.s2qr = common::readRequired<double>(ekf, "sigma2_q_r", "ekf", "TrackerManager");
    config.node.r_xyz_factor = common::readRequired<double>(ekf, "r_xyz_factor", "ekf", "TrackerManager");
    config.node.r_yaw = common::readRequired<double>(ekf, "r_yaw", "ekf", "TrackerManager");
    config.node.r_xy_delta_scale = common::readRequired<double>(ekf, "r_xy_delta_scale", "ekf", "TrackerManager");
    config.node.r_z_delta_scale = common::readRequired<double>(ekf, "r_z_delta_scale", "ekf", "TrackerManager");
    config.node.r_yaw_delta_scale = common::readRequired<double>(ekf, "r_yaw_delta_scale", "ekf", "TrackerManager");

    // --- armor pre-filter ----------------------------------------------------
    config.node.max_armor_distance = common::readRequired<double>(fs, "max_armor_distance", "TrackerManager");
    config.node.max_armor_pitch = common::readRequired<double>(fs, "max_armor_pitch", "TrackerManager");
    if (config.node.max_armor_distance <= 0.0)
        throw std::runtime_error("TrackerManager: 'max_armor_distance' must be positive");
    if (config.node.max_armor_pitch <= 0.0 || config.node.max_armor_pitch >= M_PI / 2)
        throw std::runtime_error("TrackerManager: 'max_armor_pitch' must be in (0, pi/2)");

    // --- tracker block -------------------------------------------------------
    const cv::FileNode tr = fs["tracker"];
    if (tr.empty() || !tr.isMap())
        throw std::runtime_error("TrackerManager: missing mapping 'tracker'");
    config.node.max_match_distance = common::readRequired<double>(tr, "max_match_distance", "tracker", "TrackerManager");
    config.node.max_match_yaw_diff = common::readRequired<double>(tr, "max_match_yaw_diff", "tracker", "TrackerManager");
    config.node.dz_lpf_alpha = common::readRequired<double>(tr, "dz_lpf_alpha", "tracker", "TrackerManager");
    config.node.dz_max_step = common::readRequired<double>(tr, "dz_max_step", "tracker", "TrackerManager");
    config.node.tracking_thres = common::readRequired<int>(tr, "tracking_thres", "tracker", "TrackerManager");
    config.node.lost_time_thres = common::readRequired<double>(tr, "lost_time_thres", "tracker", "TrackerManager");
    config.node.lost_time_thres_outpost =
        common::readRequired<double>(tr, "lost_time_thres_outpost", "tracker", "TrackerManager");
    config.node.lost_time_thres_balance =
        common::readRequired<double>(tr, "lost_time_thres_balance", "tracker", "TrackerManager");
    config.node.max_prediction_duration =
        common::readRequired<double>(tr, "max_prediction_duration", "tracker", "TrackerManager");
    config.node.max_dt = common::readRequired<double>(tr, "max_dt", "tracker", "TrackerManager");
    config.node.nis_window_size = common::readRequired<int>(tr, "nis_window_size", "tracker", "TrackerManager");
    config.node.nis_threshold = common::readRequired<double>(tr, "nis_threshold", "tracker", "TrackerManager");
    config.node.nis_failure_rate_threshold =
        common::readRequired<double>(tr, "nis_failure_rate_threshold", "tracker", "TrackerManager");
    config.node.nis_cooldown_after_jump =
        common::readRequired<int>(tr, "nis_cooldown_after_jump", "tracker", "TrackerManager");

    if (config.node.max_match_distance <= 0.0)
        throw std::runtime_error("TrackerManager: 'tracker.max_match_distance' must be positive");
    if (config.node.dz_max_step < 0.0)
        throw std::runtime_error("TrackerManager: 'tracker.dz_max_step' must be >= 0");
    if (config.node.tracking_thres <= 0)
        throw std::runtime_error("TrackerManager: 'tracker.tracking_thres' must be positive");
    if (config.node.lost_time_thres <= 0.0)
        throw std::runtime_error("TrackerManager: 'tracker.lost_time_thres' must be positive");
    if (config.node.max_dt <= 0.0)
        throw std::runtime_error("TrackerManager: 'tracker.max_dt' must be positive");
    if (config.node.nis_window_size <= 0)
        throw std::runtime_error("TrackerManager: 'tracker.nis_window_size' must be positive");

    // --- target_select block (manual target select timings; the on/off switch
    // is switches.json modules.target_select.enable, read by the plugin) -----
    const cv::FileNode ts = fs["target_select"];
    if (ts.empty() || !ts.isMap())
        throw std::runtime_error("TrackerManager: missing mapping 'target_select'");
    config.node.target_select_lock_timeout =
        common::readRequired<double>(ts, "lock_timeout", "target_select", "TrackerManager");
    config.node.target_select_pending_timeout =
        common::readRequired<double>(ts, "pending_timeout", "target_select", "TrackerManager");
    if (config.node.target_select_lock_timeout < 0.0)
        throw std::runtime_error("TrackerManager: 'target_select.lock_timeout' must be >= 0");
    if (config.node.target_select_pending_timeout < 0.0)
        throw std::runtime_error("TrackerManager: 'target_select.pending_timeout' must be >= 0");

    // --- rune solver block (node_params.yaml /rune_solver, T11) --------------
    // Required mapping (fail-fast): the rune branch depends on these params, so
    // a missing/partial block is a config error, not a silent default.
    const cv::FileNode rune_node = fs["rune"];
    if (rune_node.empty() || !rune_node.isMap())
        throw std::runtime_error("TrackerManager: missing mapping 'rune'");

    config.rune.compensator_type =
        common::readRequired<std::string>(rune_node, "compensator_type", "rune", "TrackerManager");
    if (config.rune.compensator_type != "resistance" &&
        config.rune.compensator_type != "ideal")
        throw std::runtime_error("TrackerManager: 'rune.compensator_type' must be "
                                 "\"resistance\" or \"ideal\"");
    // KNOWN SILENT NO-OP (documented by decision, keep as-is): "ideal" is
    // validated here but never branches — RmTrackerManager::declare()
    // unconditionally constructs rune::ResistanceCompensator, so "ideal"
    // behaves identically to "resistance" (air-drag ballistics with the
    // configured rune.resistance). Key kept for config parity only.
    config.rune.gravity = common::readRequired<double>(rune_node, "gravity", "rune", "TrackerManager");
    config.rune.bullet_speed = common::readRequired<double>(rune_node, "bullet_speed", "rune", "TrackerManager");
    config.rune.resistance = common::readRequired<double>(rune_node, "resistance", "rune", "TrackerManager");
    config.rune.angle_offset_thres =
        common::readRequired<double>(rune_node, "angle_offset_thres", "rune", "TrackerManager");
    config.rune.lost_time_thres =
        common::readRequired<double>(rune_node, "lost_time_thres", "rune", "TrackerManager");
    config.rune.auto_type_determined =
        common::readRequired<double>(rune_node, "auto_type_determined", "rune", "TrackerManager") != 0.0;

    // ekf_q / ekf_r: 4-element sequences.
    const auto read_vec4 = [&](const cv::FileNode & node, const char * key) {
        const cv::FileNode child = node[key];
        if (child.empty() || !child.isSeq() || child.size() != 4)
            throw std::runtime_error(std::string("TrackerManager: 'rune.") + key +
                                     "' must be a 4-element sequence");
        std::array<double, 4> v{};
        for (int i = 0; i < 4; ++i)
            child[i] >> v[static_cast<size_t>(i)];
        return v;
    };
    config.rune.ekf_q = read_vec4(rune_node, "ekf_q");
    config.rune.ekf_r = read_vec4(rune_node, "ekf_r");

    if (config.rune.gravity <= 0.0)
        throw std::runtime_error("TrackerManager: 'rune.gravity' must be positive");
    if (config.rune.bullet_speed <= 0.0)
        throw std::runtime_error("TrackerManager: 'rune.bullet_speed' must be positive");
    if (config.rune.angle_offset_thres <= 0.0)
        throw std::runtime_error("TrackerManager: 'rune.angle_offset_thres' must be positive");
    if (config.rune.lost_time_thres <= 0.0)
        throw std::runtime_error("TrackerManager: 'rune.lost_time_thres' must be positive");

    return config;
}

}  // namespace tracker_manager
