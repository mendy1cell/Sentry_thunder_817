#pragma once

#include "CameraManager.hpp"

namespace app_plugin
{

// DebugCameraSource — synthetic frame source (T9, debug_sim list only).
//
// Repurposed from the pre-migration placeholder SingleCameraManager (its
// ECS-gated synthetic-frame production logic is kept). Emits valid blank
// BGR frames on the FRONT image topic whenever a 0x5A-driven ECSData
// message arrives, so the full chain
//   ReceiveDecoder -> here -> ThunderDetector -> TrackerManager ->
//   PlannerControl -> SendEncoder
// runs with zero hardware. MUST NOT appear in the production list
// (its output would merge into the same LatestBuffer as the real front
// camera — LatestBuffer allows multiple publishers by design).
class SingleCameraManager final : public CameraManager
{
public:
    void declare(app::Context &context) override;

    void process(const app::Context &context) override;
};

} // namespace app_plugin
