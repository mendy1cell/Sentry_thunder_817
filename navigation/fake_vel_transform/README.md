# fake_vel_transform

唯一 `/control/chassis_cmd_vel` 发布者：把 Nav2 局部路径朝向系的速度
旋转到机器人实际朝向系（实车 legacy 四分之一路径策略移植），并叠加
受限 spin。

- 订阅 `/control/nav_cmd_vel`、`/localization/odometry`、`/local_plan`、
  `/control/spin_cmd`；发布 `/control/chassis_cmd_vel`。
- **帧语义显式分离**：`map_frame` 校验路径帧（恒为 map），
  `odometry_frame` 校验里程计帧（恒为 odom，后端统一链路
  map→odom→base_link，由顶层 launch 派生）。
- **stale-zero**：任一参考过期/非法/NaN 时只发精确正零；steady_clock
  计时；发布边界时限有上下界断言。
- **单实例**：Linux 抽象 socket 锁，无文件路径攻击面。
- **spin**：`/control/spin_cmd` 的有限值锁存到下一条
  `/control/nav_cmd_vel` 才进入输出；spin 自身不触发 chassis 发布。数值不会
  因超时清零，停止协议是显式发布 `0.0`。叠加后的角速度仍受
  `max_angular` 钳制；NaN spin fail-close 为零。
- 不发布 TF、不依赖串口。

启动：

```bash
# 台架（由 modes_launch 自动带起）：
ros2 run fake_vel_transform fake_vel_transform_node --ros-args \
  -p mode:=bench_loopback -p map_frame:=map -p base_frame:=base_link \
  -p odometry_frame:=odom -p max_linear:=0.5 -p max_angular:=1.0 \
  -p command_timeout:=0.05 -p reference_timeout:=0.08

# 实车（profile 验证后）：
ros2 run fake_vel_transform fake_vel_transform_node --ros-args \
  -p mode:=hardware_smoke -p profile_path:=.../sentry27.yaml
```

详见 `STARTUP.md`;结构与设计见仓库根 `readme.md` 第 2、4 节；源码出处见 `SOURCE.md`。
