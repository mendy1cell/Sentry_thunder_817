#include "camera_manager_plugins.hpp"

#include "class_loader.hpp"

// Rear camera: own registration name + own image topic (kImageRear) so the
// front/rear LatestBuffers can never merge (G1/G6 topic ledger).
REGISTER_PLUGIN("RearCameraManager", app_plugin::RearCameraManager)
