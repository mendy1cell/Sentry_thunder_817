# shm_link_lib: AutoAim side of the Sentry hardware_bridge shared-memory link
# (docs: Sentry_thunder_817/docs/deployment/nav-vision-refactor-plan.md, task 4.3).
#
#   shm_protocol.hpp   (header comes straight from common/sentry_hardware_bridge, see below)
#   shm_map            attach-only (plus create for tests) POSIX shm mapper
#   attitude_interp    pure attitude interpolation at an image timestamp
#   attitude_source    ring-backed interpolation (used by TrackerManager)
#   receive_core       ring/referee -> ECSData/ControlSignal/GimbalState/RefereeData
#   send_core          FireResult -> V2bCommand / SelectedTargetShm
#
# Linked statically into receive_decoder / send_encoder / tracker_manager plugin
# libraries and the unit tests (PIC, no global state).

# ---- protocol header (single source) ------------------------------------------
# The header lives only in the Sentry workspace:
#   common/sentry_hardware_bridge/include/sentry_hardware_bridge/shm_protocol.hpp
# (vision/autoaim/src/app_plugin/shm_link -> ../../../../../common/...). Layout/version
# are pinned by the ShmProtocol tests in tests/shm_link_test.cpp.
get_filename_component(SENTRY_BRIDGE_INCLUDE_DIR
    "${CMAKE_CURRENT_SOURCE_DIR}/../../../../../common/sentry_hardware_bridge/include" ABSOLUTE)
if(NOT EXISTS "${SENTRY_BRIDGE_INCLUDE_DIR}/sentry_hardware_bridge/shm_protocol.hpp")
    message(FATAL_ERROR "shm_protocol.hpp not found under ${SENTRY_BRIDGE_INCLUDE_DIR}; "
                        "vision/autoaim must stay inside the Sentry workspace")
endif()
set_property(DIRECTORY APPEND PROPERTY CMAKE_CONFIGURE_DEPENDS
    ${SENTRY_BRIDGE_INCLUDE_DIR}/sentry_hardware_bridge/shm_protocol.hpp)

add_library(shm_link_lib STATIC
    src/shm_map.cpp
    src/shm_config.cpp
    src/attitude_interp.cpp
    src/attitude_source.cpp
    src/receive_core.cpp
    src/send_core.cpp
)
set_target_properties(shm_link_lib PROPERTIES POSITION_INDEPENDENT_CODE ON)
target_include_directories(shm_link_lib PUBLIC
    ${CMAKE_CURRENT_SOURCE_DIR}/include
    ${CMAKE_CURRENT_SOURCE_DIR}/../include                          # rune/, common/
    ${SENTRY_BRIDGE_INCLUDE_DIR}                                    # sentry_hardware_bridge/shm_protocol.hpp
    ${CMAKE_CURRENT_SOURCE_DIR}/../receive_decoder/include          # receive_decoder/mapping.hpp
)
target_link_libraries(shm_link_lib PUBLIC
    app_interface_lib
    google_logger_lib
    protocol_lib
    switch_config_lib
    opencv_core
    rt
)
