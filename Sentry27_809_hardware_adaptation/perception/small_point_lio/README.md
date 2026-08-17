# Small Point LIO 定位后端

从参考仓库最小提取的 Small Point LIO（MIT，出处与排除范围见
`SOURCE.md`），已归一到与 Super-LIO 相同的契约：

- 输入 `/sensors/lidar`（PointCloud2）/ `/sensors/imu`；输出
  `/localization/odometry`（reliable 10）+ `/localization/cloud_registered`
  （best_effort 1）；`world_frame` 参数化；
- `/localization/save_map` + `/localization/reset`（真估计器重置）；
- PCD 输出目录运行时解析（`SENTRY27_LIO_OUTPUT_DIR` 或 `~/.ros/small_point_lio`）；
- 无身份静态 TF（静态变换归 robot_state_publisher/profile）。

启动：`ros2 launch hero2025_nav_bringup modes_launch.py mode:=small_point_lio`。
详见根目录 `STARTUP.md`。
