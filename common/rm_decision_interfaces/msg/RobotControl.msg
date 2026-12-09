# 机器人控制命令（云台三级仲裁，底盘小陀螺）— Protocol v2
uint8 CHASSIS_SPIN_MODE_SINE = 0      # 小陀螺正弦变速（下位机默认）
uint8 CHASSIS_SPIN_MODE_CONSTANT = 1  # 小陀螺恒定速度

uint8 GIMBAL_MODE_AUTO_PATROL = 0     # Priority 3: 默认匀速大 Yaw 巡逻
uint8 GIMBAL_MODE_SECTOR_SCAN = 1     # Priority 2: 战术扇区往复重搜
uint8 GIMBAL_MODE_LOCK_BEARING = 2    # Priority 2: 战术定向凝视

bool stop_gimbal_scan                 # 已废弃，保留兼容（Protocol v2 使用 gimbal_mode）
float32 chassis_spin_vel              # 底盘小陀螺旋转速度 (rad/s)
uint8 chassis_spin_mode               # 小陀螺模式，取 CHASSIS_SPIN_MODE_*；其他值会被拒绝
uint8 gimbal_mode 0                   # 云台仲裁模式，取 GIMBAL_MODE_*；其他值会被拒绝
float32 gaze_yaw_world 0.0            # 目标世界系大 Yaw 方位 / 扇区中心 (rad)
float32 sector_half_span 0.0          # SECTOR_SCAN 半扇区角宽 (rad, [0, pi])

