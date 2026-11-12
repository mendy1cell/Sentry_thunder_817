#顶层cmakelists
cmake_minimum_required(VERSION 3.22.0)
project(26AutoAim)
set(CMAKE_CXX_STANDARD 20)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_EXPORT_COMPILE_COMMANDS ON)

set(PROJECT_OUTPUT_DIR ${CMAKE_SOURCE_DIR}/output)
set(CMAKE_RUNTIME_OUTPUT_DIRECTORY ${PROJECT_OUTPUT_DIR})
set(CMAKE_LIBRARY_OUTPUT_DIRECTORY ${PROJECT_OUTPUT_DIR})
set(CMAKE_ARCHIVE_OUTPUT_DIRECTORY ${PROJECT_OUTPUT_DIR})

foreach(CONFIG_TYPE Debug Release RelWithDebInfo MinSizeRel)
    string(TOUPPER ${CONFIG_TYPE} CONFIG_TYPE_UPPER)
    set(CMAKE_RUNTIME_OUTPUT_DIRECTORY_${CONFIG_TYPE_UPPER} ${PROJECT_OUTPUT_DIR})
    set(CMAKE_LIBRARY_OUTPUT_DIRECTORY_${CONFIG_TYPE_UPPER} ${PROJECT_OUTPUT_DIR})
    set(CMAKE_ARCHIVE_OUTPUT_DIRECTORY_${CONFIG_TYPE_UPPER} ${PROJECT_OUTPUT_DIR})
endforeach()


# Locally bootstrapped Sophus (header-only) lives in third_party/sophus-install.
# Registered BEFORE add_subdirectory() so find_package(Sophus) inside
# src/core/utility/transform_tools (and any plugin) resolves without extra
# -D flags. Bootstrap commands: see docs/RUNTIME_ENV.md.
list(APPEND CMAKE_PREFIX_PATH ${CMAKE_SOURCE_DIR}/third_party/sophus-install)

# Vendored flatbuffers headers (third_party/flatbuffers-headers) — the
# generated foxglove schema headers under src/core/utility/foxglove include
# <flatbuffers/flatbuffers.h>, which is not installed system-wide on this
# machine (verified: pristine baseline cff980c fails to compile
# src/core/algorithm/function without it). Exposed here as a SYSTEM include
# so src/core stays untouched; see docs/RUNTIME_ENV.md.
include_directories(SYSTEM ${CMAKE_SOURCE_DIR}/third_party/flatbuffers-headers/include)

# OpenVINO 2025.x — single authoritative hint for the whole tree. Hoisted here,
# BEFORE every add_subdirectory(), so third_party/NNdeployment's
# find_package(OpenVINO REQUIRED) and every plugin/test find_package call below
# resolve from this one place. find_package(OpenVINO) reads OpenVINO_DIR (exact
# case); the lowercase openvino_DIR spelling is accepted only as a CLI alias.
# Default hint for this machine; override with -DOpenVINO_DIR=<path> /
# -Dopenvino_DIR=<path>, or CMAKE_PREFIX_PATH instead of editing this file.
if(NOT OpenVINO_DIR AND openvino_DIR)
    set(OpenVINO_DIR "${openvino_DIR}")
elseif(NOT OpenVINO_DIR)
    set(OpenVINO_DIR "/opt/intel/openvino_2025.4.0/runtime/cmake")
endif()

# Boost — required by third_party/power_rune (its CMakeLists also runs its own
# find_package(Boost REQUIRED); hoisted here so the dependency is declared at
# the assembly level. Code has no direct boost include — transitive only.
find_package(Boost REQUIRED)

add_subdirectory(src/core)
# Vendored power_rune (MIT, upstream RP-26Rune 7181abb) — must come AFTER
# src/core: power_rune_lib links core targets (time_lib, transform_tools_lib,
# threads_lib, img_viz_lib, function_lib, config_loader_lib, foxglove_viz,
# foxglove_interface_lib). See third_party/power_rune/THIRD_PARTY_NOTICE.md.
add_subdirectory(third_party/power_rune)
add_subdirectory(third_party/NNdeployment)
# Vendored rosbag_io (MIT, upstream Yancey2023/rosbag_io 272a444) — standalone
# ROS1 bag / ROS2 sqlite3 / MCAP reader-writer-converter, zero ROS dependency.
# Embedding-safe by upstream design: its tests/examples auto-disable when not
# top-level, compiler settings are target-local, and its googletest FetchContent
# is guarded by NOT TARGET GTest::gtest. Note: first configure downloads its
# pinned deps (Fast-CDR/zstd/lz4/mcap/sqlite3) into third_party/rosbag_io/
# 3rdparty_downloads/ — network required once. See its THIRD_PARTY_NOTICE.md.
add_subdirectory(third_party/rosbag_io)
add_subdirectory(src/app_plugin)

# Model deployment: copy the repo-tracked inference assets (models/) next to
# the runtime artifacts so plugins can reference stable output/models/ paths.
set(MODEL_SOURCE_DIR ${CMAKE_SOURCE_DIR}/models)
set(MODEL_OUTPUT_DIR ${PROJECT_OUTPUT_DIR}/models)
file(MAKE_DIRECTORY ${MODEL_OUTPUT_DIR})
file(GLOB MODEL_ASSETS ${MODEL_SOURCE_DIR}/*)
set(MODEL_COPY_COMMANDS)
foreach(MODEL_FILE ${MODEL_ASSETS})
    list(APPEND MODEL_COPY_COMMANDS
        COMMAND ${CMAKE_COMMAND} -E copy_if_different ${MODEL_FILE} ${MODEL_OUTPUT_DIR})
endforeach()
add_custom_target(deploy_models ALL
    ${MODEL_COPY_COMMANDS}
    COMMENT "Deploying model assets to ${MODEL_OUTPUT_DIR}")

# CTest infrastructure (framework tests live in tests/*_test.cpp).
enable_testing()
if(EXISTS ${CMAKE_SOURCE_DIR}/tests/CMakeLists.txt)
    add_subdirectory(tests)
endif()

# 仿真接入层（rm_aim_sim）: 仿真专用、与实车有差异的插件/下位机模型/配置，入口见 src/sim_plugin/CMakeLists.txt 顶部注释。
# 放在 enable_testing() 之后以便注册自带单测；缺依赖时子目录自行跳过，不影响实车构建。
option(BUILD_SIM_PLUGIN "Build rm_aim_sim integration (src/sim_plugin)" ON)
if(BUILD_SIM_PLUGIN)
    add_subdirectory(src/sim_plugin)
endif()
