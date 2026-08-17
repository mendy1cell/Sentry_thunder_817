# ign_sim_pointcloud_tool

由参考工程 `pb2025_sentry_nav-main/ign_sim_pointcloud_tool` 迁入的 ROS 2 组件包。

## 作用与边界

订阅仿真器的 `sensor_msgs/msg/PointCloud2`，输出增加 `intensity`、`ring`、`time`
字段的 `sensor_msgs/msg/PointCloud2`。默认接口为：

| 方向 | 话题 | 类型 | QoS |
| --- | --- | --- | --- |
| 输入 | `/livox/lidar/pointcloud` | `sensor_msgs/msg/PointCloud2` | SensorData（best effort） |
| 输出 | `/velodyne_points` | `sensor_msgs/msg/PointCloud2` | SensorData（best effort） |

它用于仍要求 Velodyne 风格 `ring/time` 字段的 PointCloud2 消费端；**它不转换为
`livox_ros_driver2/msg/CustomMsg`，也不能用于 Super-LIO 的 Livox 模式。** 当前仿真中
Super-LIO 直接订阅 `ros2_livox_simulation` 插件提供的 `/livox/lidar` CustomMsg。

`time` 是按 `horizon_scan` 和 0.1 秒扫描周期合成的相对秒数；此格式只适合该辅助
PointCloud2 链路，不能替代 Livox CustomMsg 的纳秒 `offset_time`。

## 参数

- `pcd_topic`：输入 PointCloud2，默认 `/livox/lidar/pointcloud`。
- `output_topic`：输出 PointCloud2，默认 `/velodyne_points`。
- `n_scan`、`horizon_scan`、`ang_bottom`、`ang_res_y`：生成 ring/time 所用的扫描模型。

Ubuntu 24.04 + ROS 2 Jazzy 上先运行 `rosdep install --from-paths src --ignore-src
--rosdistro jazzy -r -y`，再由 colcon 解析 `rclcpp`、`sensor_msgs`、`pcl_conversions`。
