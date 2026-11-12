#pragma once

// Single source of truth for Context topic names used by the migrated
// rm-vision plugin chain (see .omo/plans/rm-vision-to-autoaim-frame.md,
// "串联拓扑与全局约定" topic 台账).
//
// Topics are COMPILE-TIME constants on purpose: LatestBuffer allows multiple
// publishers to merge silently (context.hpp), so wiring mistakes must be
// prevented at build time, not by config.
//
// HARD RULE (G1): the rear NN result (kNnRear) must NEVER be consumed by
// TrackerManager — the rear chain has no tracker; PlannerControl eats rear
// detections directly (rm_vision parity, rm_serial_driver.cpp:235-239,715-727).

namespace plugin_topics
{

// --- LatestChannel (ReceiveDecoder publishes) ------------------------------
inline constexpr const char *kEcs = "ecs";                 // ECSData
inline constexpr const char *kControl = "control";         // ControlSignal
inline constexpr const char *kReferee = "referee";         // RefereeData
inline constexpr const char *kGimbalState = "gimbal_state"; // GimbalState (0x5E)

// --- LatestBuffer (image chain) ---------------------------------------------
inline constexpr const char *kImageFront = "image_front";  // FrontCameraManager -> ThunderDetector
inline constexpr const char *kImageRear = "image_rear";    // RearCameraManager -> RearThunderDetector

// --- LatestBuffer (detection / tracking chain) ------------------------------
inline constexpr const char *kNnFront = "nn_front";        // ThunderDetector -> TrackerManager
inline constexpr const char *kNnRear = "nn_rear";          // RearThunderDetector -> PlannerControl (NO tracker!)

// --- LatestBuffer (decision / output chain) ---------------------------------
inline constexpr const char *kTrack = "track";             // TrackerManager -> PlannerControl
inline constexpr const char *kFire = "fire";               // PlannerControl -> SendEncoder
inline constexpr const char *kChassisCmd = "chassis_cmd";  // DecisionBridge  -> SendEncoder

} // namespace plugin_topics
