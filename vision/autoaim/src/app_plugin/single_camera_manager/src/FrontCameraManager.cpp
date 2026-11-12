#include "camera_manager_plugins.hpp"

#include "class_loader.hpp"

// Front camera keeps the registration name "CameraManager"
// (config/runtime_config.json already loads this name; the front camera IS
// the default chain). SingleCameraManager.cpp IS DebugCameraSource — the
// debug synthetic-frame source — built as its own shared library
// (see single_camera_manager/CMakeLists.txt).
REGISTER_PLUGIN("CameraManager", app_plugin::FrontCameraManager)
