# sentry_hardware_bridge

实车 MCU 串口协议的安全桥接包。三层：

- **纯 codec 库**（无 ROS/串口依赖）：9 种冻结包类型的显式字节解析/
  编码、独立实现的反射 CRC16、typed error（无异常泄漏到调用方）。
- **transport 层**：严格 profile 解析（类型/词法/范围三层）、
  by-id 稳定设备校验、独占串口、迭代有界流解析。
- **ROS 节点 `hardware_bridge`**：唯一 MCU 写者；下行订阅
  `/control/chassis_cmd_vel`（0xA4）、`/tracker/target`（0xA5）、
  `/rune_solver/cmd_gimbal`（0xA6）、`/robot_control`（0xA3）并编码发送；
  上行解码后发布 `/vision_state`、`/gimbal_state`、`/tf`
  （odom→gimbal_link）、`/aiming_point`，以及裁判数据
  `/all_robot_hp`、`/robot_status`、`/game_status`
  （rm_decision_interfaces，与已退役的 rm_serial_driver 同名同型）。启动先写精确
  零帧；看门狗超时/任何故障写一次零帧后永久停止、无重连；只有底盘命令
  刷新看门狗，视觉/云台/控制下行不刷新（fail-closed 保持）。

协议契约（`config/mcu_protocol.yaml` + golden frames）已用实机源文件
独立核验（布局/CRC/字节逐一一致），见 `docs/hardware/mcu-field-map.md`。

## 运行方式

```bash
# bench_loopback：PTY 台架（无实车）
ros2 run sentry_hardware_bridge hardware_bridge --ros-args \
  -p mode:=bench_loopback -p device_path:=/dev/pts/N \
  -p watchdog_timeout:=0.2 -p linear_limit:=0.5 -p angular_limit:=1.0

# hardware_smoke：实车（profile 未验证前拒绝开串口）
ros2 run sentry_hardware_bridge hardware_bridge --ros-args \
  -p mode:=hardware_smoke -p profile_path:=.../sentry27.yaml
```

推荐通过顶层 `modes_launch.py` 组合启动（见 `STARTUP.md`）。结构与
结构与设计见仓库根 `readme.md` 第 2、4 节。
