# Migration task T4: front/rear HikSDK capture plugins in ONE shared library
# (name unchanged from the placeholder era).
set(CAMERA_MANAGER_PLUGIN_TARGET single_camera_manager_plugin_lib)

add_library(${CAMERA_MANAGER_PLUGIN_TARGET} SHARED
    src/hik_camera.cpp
    src/HikCameraManagerBase.cpp
    src/FrontCameraManager.cpp
    src/RearCameraManager.cpp)
target_include_directories(${CAMERA_MANAGER_PLUGIN_TARGET} PUBLIC
    ${CMAKE_CURRENT_SOURCE_DIR}/include
    ${CMAKE_SOURCE_DIR}/src/app_plugin/include)  # plugin_topics.hpp
target_link_libraries(${CAMERA_MANAGER_PLUGIN_TARGET} PUBLIC
    app_interface_lib class_loader_lib google_logger_lib hik_sdk_lib)

# ---------------------------------------------------------------------------
# DebugCameraSource (T9): the pre-migration placeholder, repurposed as a
# synthetic frame source for the debug_sim list. Its own SHARED library —
# it is NOT part of single_camera_manager_plugin_lib and MUST NOT appear in
# the production list (a second publisher on image_front would silently
# merge with the real front camera).
# ---------------------------------------------------------------------------
add_library(debug_camera_source_plugin_lib SHARED src/SingleCameraManager.cpp)
target_include_directories(debug_camera_source_plugin_lib PUBLIC
    ${CMAKE_CURRENT_SOURCE_DIR}/include
    ${CMAKE_SOURCE_DIR}/src/app_plugin/include)  # plugin_topics.hpp
target_link_libraries(debug_camera_source_plugin_lib PUBLIC
    app_interface_lib class_loader_lib google_logger_lib)

# ---------------------------------------------------------------------------
# Deploy the vendor SDK runtime next to the plugin (chosen over a system
# install / LD_LIBRARY_PATH) so that `ldd output/libsingle_camera_manager_plugin_lib.so`
# resolves libMvCameraControl. $ORIGIN rpath makes the copied set authoritative.
# NOTE: HIK_SDK_ROOT / arch selection live in src/app_plugin/CMakeLists.txt
# but are set AFTER this subdirectory is added, so the path is recomputed
# locally from this directory (hikSDK/ lives right here; content is read-only).
# ---------------------------------------------------------------------------
if(CMAKE_SYSTEM_PROCESSOR MATCHES "^(aarch64|arm64)$")
    set(T4_HIK_SDK_ARCH arm64)
else()
    set(T4_HIK_SDK_ARCH amd64)
endif()
set(T4_HIK_SDK_LIB_DIR ${CMAKE_CURRENT_SOURCE_DIR}/hikSDK/lib/${T4_HIK_SDK_ARCH})

add_custom_command(TARGET ${CAMERA_MANAGER_PLUGIN_TARGET} POST_BUILD
    COMMAND ${CMAKE_COMMAND} -E copy_if_different
        ${T4_HIK_SDK_LIB_DIR}/libFormatConversion.so
        ${T4_HIK_SDK_LIB_DIR}/libMediaProcess.so
        ${T4_HIK_SDK_LIB_DIR}/libMvCameraControl.so
        ${T4_HIK_SDK_LIB_DIR}/libMVRender.so
        ${T4_HIK_SDK_LIB_DIR}/libMvUsb3vTL.so
        $<TARGET_FILE_DIR:${CAMERA_MANAGER_PLUGIN_TARGET}>
    COMMENT "Deploying hikSDK runtime libraries next to camera plugin")

set_target_properties(${CAMERA_MANAGER_PLUGIN_TARGET} PROPERTIES
    BUILD_RPATH "\$ORIGIN"
    INSTALL_RPATH "\$ORIGIN")
