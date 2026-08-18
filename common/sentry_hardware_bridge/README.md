# sentry_hardware_bridge

实车 MCU 串口协议的安全桥接包。三层：

- **纯 codec 库**（无 ROS/串口依赖）：9 种冻结包类型的显式字节解析/
  编码、独立实现的反射 CRC16、typed error（无异常泄漏到调用方）。
- **transport 层**：严格 profile 解析（类型/词法/范围三层）、
  by-id 稳定设备校验、独占串口、迭代有界流解析。
- **ROS 节点 `hardware_bridge`**：唯一 `/control/chassis_cmd_vel` 订阅者
  与唯一 MCU 写者；启动先写精确零帧；看门狗超时/任何故障写一次零帧后
  永久停止、无重连；只发诊断，绝不发布部分填充的裁判消息。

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
