#pragma once
// ============================================================================
// tracker_mapping — THE authoritative 12D-state <-> framework-type mapping
// (plan T6c, golden-tested in tests/tracker_mapping_test.cpp).
//
// Mapping authority: /home/ben/VSG/reference/rm_vision_ws/src/rm_auto_aim/
//   auto_aim_interfaces/msg/Target.msg (field order) and tracker.hpp
//   12D state comment: xc(0) vxc(1) yc(2) vyc(3) za(4) vza(5) yaw(6)
//   vyaw(7) r1(8) r2(9) dz1(10) dz2(11).
//
//   (xc, vxc, yc, vyc, za, vza, yaw, v_yaw, r1) -> Aim.armor_state[0..8]
//   r2  (state 9)  -> Aim.another_R
//   dz  (state 10) -> Aim.delta_y
//   dz2 (state 11) -> Aim.another_dz
//   armors_num / target_id / tracking            -> TrackResult fields
//
// NOTE (rm_vision publishing nuance, kept OUT of this mapping on purpose):
// the ROS tracker_node published radius_1/radius_2 via pair-swapping getters
// (upstream getCurrentR()/getOtherR() — the local getOtherR() port was dead
// and removed), which swap r1/r2 depending on the current armor pair. This
// framework maps the snapshot state indices 1:1 (literal r1/r2 above); the
// pair re-basing happens one step earlier, in TrackerNodeCore::process
// (toCurrentArmorBasis): snapshot.state already has r1/z = the tracked armor,
// r2/z+dz = the adjacent pair (4 plates), z+{0,dz,dz2} per plate (outpost).
// ============================================================================

#include <Eigen/Dense>

#include "tracker_manager/armor_solver.hpp"
#include "tracker_manager/tracker_node_core.hpp"

#include "type/InputFrameWithNNResults.hpp"
#include "type/TrackResult.hpp"

namespace tracker_manager
{

// 12D state -> Aim. armor_class is the index of the target id in
// kArmorNames ("guard"=0, "1"=1 ... "base_big"=8); -1 when unknown.
[[nodiscard]] Aim mapToAim(const Eigen::VectorXd & state, int armor_class);

// armor-class lookup from a target id string (-1 when not found).
[[nodiscard]] int armorClassFromId(const std::string & id);

// Full TrackResult assembly for one frame:
//   timestamp / mode  <- InputFrame (frame timestamp, ecs mode)
//   tf_tree           <- odom->gimbal->camera chain from the ecs snapshot
//   aims              <- single Aim built from the snapshot state (when tracking)
//   armors_num / target_id / tracking <- snapshot
[[nodiscard]] TrackResult makeTrackResult(const TargetSnapshot & snapshot,
                                          const InputFrameWithNNResults & frame,
                                          const CameraExtrinsics & extrinsics);

}  // namespace tracker_manager
