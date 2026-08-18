# MCU 0x5E gimbal_state uplink, republished by sentry_hardware_bridge.
# Field names mirror the frozen mcu_protocol.yaml packet fields exactly.
std_msgs/Header header
bool small_yaw_ready
float64 roll
float64 pitch
float64 small_yaw_abs
float64 big_yaw_abs
float64 small_yaw_rel
