#pragma once
// ============================================================================
// tracker_config — config/plugins/TrackerManager.json loader (declare()-time
// fail-fast). Values are the node_params.yaml /armor_tracker block carried
// over ITEM BY ITEM (plan T6f) plus the static extrinsics (launch_params.yaml
// odom2camera + URDF camera_optical_joint) and the camera intrinsics path.
//
// The zupt_* / radius_min / radius_max / min_jump_* entries exist in
// node_params.yaml but are NOT consumed by the rm_vision armor_tracker source
// (no reference in tracker_node.cpp / tracker.cpp — verified by grep). The
// former validate-then-discard parity reads were removed here as dead config
// surface, together with the matching keys in TrackerManager.json; a future
// consumer must re-introduce both the keys and the reads.
// ============================================================================

#include <filesystem>
#include <string>

#include "tracker_manager/armor_solver.hpp"
#include "tracker_manager/rune_solver.hpp"
#include "tracker_manager/tracker_node_core.hpp"
#include "tracker_manager/estimator_recorder.hpp"

namespace tracker_manager
{

struct TrackerConfig
{
    // Intrinsics (same yaml the detector consumes) + static extrinsics
    std::filesystem::path camera_info_path;   // executable-root relative
    CameraExtrinsics extrinsics;

    // target_frame: only "odom" is supported (fixed semantic of the
    // ecs-snapshot chain); anything else fails declare().
    std::string target_frame = "odom";

    // rune_engine: "legacy" (default — existing RuneSolver chain) |
    // "power_rune" (vendored power_rune lib, plan integrate-power-rune T3).
    // Missing/unknown value falls back to "legacy" (loader LOG(WARNING)).
    std::string rune_engine = "legacy";

    // Node core params (see TrackerNodeParams for the rm_vision defaults).
    TrackerNodeParams node;

    // Rune solver params (node_params.yaml /rune_solver block, T11). Loaded
    // from the "rune" mapping; see loadTrackerConfig.
    RuneSolver::Params rune;

    EstimatorRecordConfig estimator_record;
};

// Parses + validates TrackerManager.json. Throws std::runtime_error on
// missing keys / bad values (declare() fail-fast contract, README §1).
// `executable_root` is the repo root as resolved from /proc/self/exe
// (main.cpp:179-181 parity) used to anchor the relative camera_info_path.
[[nodiscard]] TrackerConfig loadTrackerConfig(const std::filesystem::path & json_path,
                                              const std::filesystem::path & executable_root);

}  // namespace tracker_manager
