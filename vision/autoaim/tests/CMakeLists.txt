# Framework test registry (ctest).
#
# Convention: every tests/*_test.cpp becomes its own test executable registered
# with ctest. CONFIGURE_DEPENDS re-globs whenever the glob results would change,
# so test files added later (possibly by parallel tasks, e.g. protocol_test.cpp)
# are picked up on the next build without editing this file. An EMPTY glob is
# valid — it produces zero targets and must NOT be a configure error.
file(GLOB TEST_SOURCES CONFIGURE_DEPENDS ${CMAKE_SOURCE_DIR}/tests/*_test.cpp)

find_package(GTest REQUIRED)

foreach(TEST_SOURCE ${TEST_SOURCES})
    get_filename_component(TEST_NAME ${TEST_SOURCE} NAME_WE)
    add_executable(${TEST_NAME} ${TEST_SOURCE})
    target_link_libraries(${TEST_NAME} PRIVATE GTest::gtest GTest::gtest_main pthread)
    # Shared protocol helpers live in src/app_plugin/common (parallel task T1).
    # Link them when that target exists; otherwise tests stay self-contained.
    if(TARGET protocol_lib)
        target_link_libraries(${TEST_NAME} PRIVATE protocol_lib)
    endif()
    # TX codec pure functions (parallel task T8) — same implementation the
    # SendEncoder plugin ships. Guarded the same way as protocol_lib.
    if(TARGET send_encoder_codec_lib)
        target_link_libraries(${TEST_NAME} PRIVATE send_encoder_codec_lib)
    endif()
    # Target selection pure functions (task T7) — same implementation the
    # PlannerControl plugin ships. Guarded the same way as protocol_lib.
    if(TARGET fire_control_selector_lib)
        target_link_libraries(${TEST_NAME} PRIVATE fire_control_selector_lib)
    endif()
    # Camera plugin config parser (task T4): camera_config_test reuses
    # parseCameraParameters from the plugin library.
    if(TARGET single_camera_manager_plugin_lib)
        target_link_libraries(${TEST_NAME} PRIVATE single_camera_manager_plugin_lib)
    endif()
    # Detector cores (ThunderDetector + classic_detector) live in the detector
    # plugin target (tasks T5/T10). Link them for the gen2 packing/config seam
    # tests and the classic light-bar/classifier/mutual-exclusion test.
    # OpenVINO/OpenCV imported targets are directory-scoped, so re-find them
    # for this sibling dir.
    if(${TEST_NAME} MATCHES "^(classic_detector_test|thunder_detector_test)$" AND TARGET NNdetect_lib)
        find_package(OpenVINO REQUIRED CONFIG)
        find_package(OpenCV REQUIRED COMPONENTS core imgproc calib3d dnn)
        target_link_libraries(${TEST_NAME} PRIVATE NNdetect_lib)
    endif()
    # Tracker core (task T6): ported EKF/UKF/12D tracker + node core + mapping
    # + PnP/transform seam, shared with these four ctest executables only.
    if(${TEST_NAME} MATCHES "^(ekf_test|ukf_test|integration_test|tracker_mapping_test)$"
            AND TARGET tracker_core_lib)
        target_link_libraries(${TEST_NAME} PRIVATE tracker_core_lib)
    endif()
    add_test(NAME ${TEST_NAME} COMMAND ${TEST_NAME})
endforeach()

# viz_config_test: pure parse seam of config/visualize.json. parseVizConfig and
# the viz:: query functions live in foxglove_viz (viz_config.cpp, picked up by
# its GLOB_RECURSE); config_loader_lib + opencv_core arrive transitively via
# foxglove_viz's PUBLIC link.
if(TARGET viz_config_test AND TARGET foxglove_viz)
    target_link_libraries(viz_config_test PRIVATE foxglove_viz)
endif()

# switch_config_test: pure parse seam of config/switches.json (deployment
# switches: protocol dialect + module opt-out switches). parseSwitchConfig and
# the switch_cfg:: query functions live in switch_config_lib
# (src/switch_config/switch_config.cpp); config_loader_lib + opencv_core
# arrive transitively via switch_config_lib's PUBLIC link.
if(TARGET switch_config_test AND TARGET switch_config_lib)
    target_link_libraries(switch_config_test PRIVATE switch_config_lib)
endif()

# T11 rune_test: links tracker_core_lib (curve_fitter, Ceres). The gen1 rune
# detector core link was retired with the gen1 NN chain (task 9); the gen2
# rune packing seam is covered by thunder_detector_test.
if(TARGET rune_test)
    if(TARGET tracker_core_lib)
        target_link_libraries(rune_test PRIVATE tracker_core_lib)
        find_package(Ceres REQUIRED)
        target_link_libraries(rune_test PRIVATE Ceres::ceres)
    endif()
endif()

# T2 rune_tf_test (integrate-power-rune): compiles the car_frame TF adapter
# (rune_tf_adapter.cpp) DIRECTLY as a source — do NOT add it to
# src/app_plugin/tracker_manager/CMakeLists.txt (parallel task T1 edits that
# file; plan task T3 adds the adapter to tracker_core_lib). The adapter needs
# only transform_tools + ECSData + time, all transitively via app_interface_lib.
if(TARGET rune_tf_test)
    target_sources(rune_tf_test PRIVATE
        ${CMAKE_SOURCE_DIR}/src/app_plugin/tracker_manager/src/rune_tf_adapter.cpp)
    target_include_directories(rune_tf_test PRIVATE
        ${CMAKE_SOURCE_DIR}/src/app_plugin/tracker_manager/include)
    target_link_libraries(rune_tf_test PRIVATE
        app_interface_lib)  # types (ECSData) + time + transform_tools_lib transitively
endif()

# T5 rune_power_mode_test (integrate-power-rune): compiles the header-only
# class-map/latch adapt (tracker_manager/power_rune_adapt.hpp) and the rune_cmd
# mapper (fire_control/power_rune_cmd.hpp) DIRECTLY. power_rune_interface_lib
# supplies RuneSendData (+ OpenCV/time/transform_tools transitively);
# app_interface_lib supplies FireResult/ECSData types. OpenCV re-found here for
# the <opencv2/...> include pulled by power_rune_interface.hpp.
if(TARGET rune_power_mode_test)
    target_include_directories(rune_power_mode_test PRIVATE
        ${CMAKE_SOURCE_DIR}/src/app_plugin/tracker_manager/include
        ${CMAKE_SOURCE_DIR}/src/app_plugin/fire_control_system/include
        ${CMAKE_SOURCE_DIR}/src/app_plugin/include)  # common/math.hpp
    find_package(OpenCV REQUIRED COMPONENTS core imgproc)
    target_link_libraries(rune_power_mode_test PRIVATE
        app_interface_lib
        power_rune_interface_lib)
endif()

# T6 rune_loopback_test (integrate-power-rune): 0xA6 in-memory loopback —
# fire_control::make_power_rune_cmd (header-only) → PacketEncoder::encode_rune
# → SendPacketRune decode + CRC16. power_rune_interface_lib supplies
# RuneSendData; app_interface_lib supplies FireResult/ECSData. protocol_lib +
# send_encoder_codec_lib (packet_encoder/crc16) are already linked by the
# glob loop above. OpenCV re-found for <opencv2/...> pulled by
# power_rune_interface.hpp.
if(TARGET rune_loopback_test)
    target_include_directories(rune_loopback_test PRIVATE
        ${CMAKE_SOURCE_DIR}/src/app_plugin/fire_control_system/include
        ${CMAKE_SOURCE_DIR}/src/app_plugin/include)  # common/math.hpp
    find_package(OpenCV REQUIRED COMPONENTS core imgproc)
    target_link_libraries(rune_loopback_test PRIVATE
        app_interface_lib
        power_rune_interface_lib)
endif()

# Shared-memory link to the Sentry hardware_bridge (nav-vision-refactor-plan 4.3):
# shm_link_lib = mapper + attitude interpolation + receive/send cores.
# tx codec (send_encoder_codec_lib) is linked by the glob loop above for the
# byte-for-byte comparison with the serial encoder.
foreach(shm_test shm_link_test shm_stress_test)
    if(TARGET ${shm_test} AND TARGET shm_link_lib)
        target_link_libraries(${shm_test} PRIVATE shm_link_lib rt)
        target_compile_definitions(${shm_test} PRIVATE
            SHM_TEST_SOURCE_ROOT="${CMAKE_SOURCE_DIR}")
    endif()
endforeach()
if(TARGET shm_stress_test)
    set_tests_properties(shm_stress_test PROPERTIES TIMEOUT 120)
endif()
