# 机器人控制命令（云台，底盘）
uint8 CHASSIS_SPIN_MODE_SINE = 0      # 小陀螺正弦变速（下位机默认）
uint8 CHASSIS_SPIN_MODE_CONSTANT = 1  # 小陀螺恒定速度
bool stop_gimbal_scan # 是否停止云台扫描 0->扫描状态 1->停止扫描
float32 chassis_spin_vel # 底盘小陀螺旋转速度 (rad/s)
uint8 chassis_spin_mode # 小陀螺模式，取 CHASSIS_SPIN_MODE_*；其他值会被拒绝
