# MCU 0x5A vision_state uplink, republished by sentry_hardware_bridge.
# Field names mirror the frozen mcu_protocol.yaml packet fields exactly.
std_msgs/Header header
# 0 -> red, 1 -> blue (enemy color to detect)
uint8 detect_color
bool reset_tracker
# 0 -> off, 1 -> on (controlled by MCU)
bool rune_enable
float64 roll
float64 pitch
float64 yaw
float64 aim_x
float64 aim_y
float64 aim_z
