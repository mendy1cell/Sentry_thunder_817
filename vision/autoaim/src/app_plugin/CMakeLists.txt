# Public framework examples keep the original plugin names and topology.
add_subdirectory(shm_link)  # before the plugins that link shm_link_lib
add_subdirectory(single_camera_manager)
add_subdirectory(detector)
add_subdirectory(fire_control_system)
add_subdirectory(receive_decoder)
add_subdirectory(send_encoder)
add_subdirectory(tracker_manager)
add_subdirectory(decision_bridge)

# Shared migration helpers (serial port utility, protocol library). Guarded so
# this file keeps working before/after the parallel task lands common/.
if(EXISTS ${CMAKE_CURRENT_SOURCE_DIR}/common/CMakeLists.txt)
    add_subdirectory(common)
endif()

# ---------------------------------------------------------------------------
# Migration dependencies (rm-vision integration)
# ---------------------------------------------------------------------------

# OpenVINO 2025.x — hint hoisted to top-level CMakeLists.txt (single authority).
find_package(OpenVINO REQUIRED CONFIG)

# Ceres — rune sine curve fitting (curve_fitter).
find_package(Ceres REQUIRED)

# OpenCV components used by detector / tracker plugins.
find_package(OpenCV REQUIRED COMPONENTS core imgproc calib3d)

# ---------------------------------------------------------------------------
# HikSDK — vendor camera SDK, vendored verbatim under single_camera_manager/.
# Select the library set by target architecture and expose it as an INTERFACE
# target (hik_sdk_lib) that camera plugins link against.
# ---------------------------------------------------------------------------
set(HIK_SDK_ROOT ${CMAKE_CURRENT_SOURCE_DIR}/single_camera_manager/hikSDK)
if(CMAKE_SYSTEM_PROCESSOR MATCHES "^(aarch64|arm64)$")
    set(HIK_SDK_ARCH arm64)
elseif(CMAKE_SYSTEM_PROCESSOR MATCHES "^(x86_64|amd64)$")
    set(HIK_SDK_ARCH amd64)
else()
    message(FATAL_ERROR
        "hikSDK: unsupported CMAKE_SYSTEM_PROCESSOR '${CMAKE_SYSTEM_PROCESSOR}' "
        "(expected x86_64/amd64 or aarch64/arm64)")
endif()

find_library(HIK_SDK_MVCAMERACONTROL
    NAMES MvCameraControl
    PATHS ${HIK_SDK_ROOT}/lib/${HIK_SDK_ARCH}
    NO_DEFAULT_PATH)
if(NOT HIK_SDK_MVCAMERACONTROL)
    message(FATAL_ERROR
        "hikSDK: libMvCameraControl not found under "
        "${HIK_SDK_ROOT}/lib/${HIK_SDK_ARCH} — was the SDK vendored correctly?")
endif()

add_library(hik_sdk_lib INTERFACE)
target_include_directories(hik_sdk_lib INTERFACE ${HIK_SDK_ROOT}/include)
target_link_libraries(hik_sdk_lib INTERFACE ${HIK_SDK_MVCAMERACONTROL})
