# Super-LIO 定位后端

实机 Super-LIO 的字节级导入 + 归一适配（GPLv3，出处见 `SOURCE.md`）。

- 输入 `/sensors/lidar` + `/sensors/imu`；输出 `/localization/odometry`
  （reliable 10）与 `/localization/cloud_registered`（best_effort 1）；
- `world_frame` 参数化：无重定位=map，有重定位=odom（顶层 launch 派生）；
- `/localization/save_map`、`/localization/reset` 服务；
- LIVOX CustomMsg 路径可选编译（`SENTRY_LIVOX_DRIVER`），未编译时
  请求 LIVOX 类型 fail-closed 拒绝启动；
- 配准数学文件哈希冻结，`validate_lio_imports.py` 强制。

启动：`ros2 launch hero2025_nav_bringup modes_launch.py mode:=super_lio`
（或 `backend:=super_lio` + replay/hardware_smoke）。详见根目录
`STARTUP.md`。
