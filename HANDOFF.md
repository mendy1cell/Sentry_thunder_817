# 自瞄实车测试指引

> 原《rm_vision_ws 改造交接文档 v2》(2026-08-17)的后续。
> 交接期三任务(dz2 协议对齐 / PCA 灯条修正 / R 的 delta_angle 自适应)
> 与四项整机整合(串口单主 / target_adapter / frame 链 / tovision 路由)
> 均已落地并入统一工作区,相关施工细节已删除,历史版本见 git。
> 本文只保留实车测试需要的内容:协议约束、实车验证指引、调参边界。

## 1. MCU 线协议约束(联调必读)

`common/sentry_hardware_bridge/config/mcu_protocol.yaml` 以 SHA256 锁定
526 旧栈的 `packet.hpp`、`crc.cpp` 与驱动行为。协议为 115200 8N1、
little-endian、CRC16 reflected `0x8408`(init `0xffff`,末两字节 low/high,
覆盖前 `N-2` 字节)。

关键报文:

| Header | 名称 | 方向(上位机视角) | 长度 | 备注 |
|---:|---|---|---:|---|
| `0x5A` | `vision_state` | MCU -> PC | 28B | color/reset/rune + roll/pitch/yaw/aim_xyz |
| `0x5E` | `gimbal_state` | MCU -> PC | 24B | 云台状态 |
| `0x5B`-`0x5D` | HP/game/robot | MCU -> PC | 35/6/10B | 裁判与机器人状态 |
| `0xA5` | `vision_target` | PC -> MCU | 52B | 目标 12 个 float,含 `dz2` |
| `0xA4` | `chassis_twist` | PC -> MCU | 27B | 底盘速度 |
| `0xA6` | `rune_command` | PC -> MCU | 24B | 大符角度指令 |
| `0xA3` | `robot_control` | PC -> MCU | 8B | 停止扫描/底盘旋转 |

铁律:不得改变任一包的线上布局、包长、CRC 或 header。若要升级协议,
必须同时更新 MCU 固件、`mcu_protocol.yaml`、`sentry_hardware_bridge`
和自瞄驱动,缺一即断链。

## 2. 实车测试顺序

### 2.1 联调前置

1. 确认 MCU 固件遵循 526 的 52B `vision_target` 合同(抓一帧真实 0xA5
   比对;若固件是旧 48B,先刷固件再跑上位机,否则目标包被拒且可能失步)。
2. 独立自瞄联调用:

```bash
ros2 launch hero2025_nav_bringup modes_launch.py \
  mode:=vision_standalone device_path:=/dev/ttyUSB0
```

`rm_serial_driver` 直接开 MCU 串口(显式 `device_path`,无回退)。
整机模式下串口主权在 `sentry_hardware_bridge`,自瞄走 ROS 话题,
不再独占串口。

3. 每项测试**前后各录一份 rosbag**(`/detector/armors`、
   `/tracker/target`、`/aiming_point`),不要凭主观画面下结论。

### 2.2 任务一验证:0xA5 / dz2 端到端

通过标准:

- 实机 MCU 接收后 CRC 正常,云台/火控状态正常更新;不得出现连续
  CRC error 或丢帧。
- `tracking=true` 时 `dz2` 来自 tracker 状态 index 11
  (`/tracker/target` 的 `dz2` 字段);后视盲跟默认目标 `dz2=0`。
- 回归:`/detector/armors`、`/tracker/target`、0x5A 接收正常。

失败特征:MCU 端连续 CRC error → 包长/字段序不对,用逻辑分析仪或
串口抓包对照 §1 报文表逐字节排查。

### 2.3 任务二验证:PCA 灯条修正(传统 detector 路径)

`use_pca: true` 已是默认;切换该参数后**必须重启 armor_detector**
(构造期创建,运行时 `ros2 param set` 不生效)。

通过标准(用有透视倾斜的装甲 A/B 对比录包):

- PnP 距离、yaw 抖动不劣化;正对装甲差异很小属正常。
- OpenVINO 主路径不受影响(本修正只作用于传统 detector)。

### 2.4 任务三验证:R 的 delta_angle 自适应(实车调参)

当前基线:`filter_type: "ukf"`、`r_xyz_factor: 2.0e-3`、
`r_yaw: 4e-2`、`r_xy_delta_scale: 0.45`、`r_z_delta_scale: 0.8`、
`r_yaw_delta_scale: 0.15`。

调参铁则:

- **一次只改一个维度**,以 NIS 和录包曲线决定,不无证据整体搬运。
- 4 维测量的一致 EKF/UKF NIS 均值目标约为 4。快速旋转侧视时:
  - NIS 长期显著 > 4:R 偏小,增大对应 delta scale 或基准 R;
  - 正对目标抖动大且 NIS 很低:R 偏大,减小基准 R;
  - NIS 看门狗(阈值 9.49)误触发/漏报:同时检查窗口和失败率阈值。
- 526 旧车实测参数可作第二轮参考:`r_xyz_factor: 2.4e-3`、
  `r_yaw: 2e-2`(其余 Q 参数与当前基底不同,不可一起搬)。
- 回滚:恢复旧四个 `r_*_vyaw_*` yaml 参数与旧成员、tanh `u_r`
  (见 git 历史);`u_q` 不参与回滚。

```bash
colcon test --packages-select armor_tracker   # test_ekf/test_ukf/test_integration 先过
```

## 3. 协议演进备忘(protocol v2)

时间软同步/`TimeSynchronizer` 已否决,理由存档:0x5A 加 4B 时间戳变 32B,
旧 28B 帧的 CRC 校验位置错位、`crc_ok` 必 false,TF/颜色/重置全在
`crc_ok` 分支内,"mcu_timestamp==0 自动回退"无法执行。旧 526 实战栈同样
只用固定 `timestamp_offset: 0.006`。

未来若确有需求,必须走完整链路:

```text
MCU 固件时间戳定义与采样时刻
  -> 更新 mcu_protocol.yaml / packet metadata / bridge codec
  -> 更新 bridge 的 RX 发布接口
  -> 更新自瞄驱动
  -> 新旧协议版本协商或双格式缓冲解析
  -> 实机时间同步标定
```

若届时移植 QD `TimeSynchronizer`,须先修复其三个已知问题:`reset()`
未初始化 `expected_pc_time_`;MCU 重启被 `diff < -10000` 错判为溢出;
端口重连后没有 `time_sync_.reset()`。

可选加固(独立任务,不与协议改动混做):串口接收改缓冲区累积 + CRC
验证 + 失败丢弃至下一合法 header 重同步,线上字节不变,用真实串口
断帧测试验证。

## 4. 总验收清单(实车)

| # | 检查项 | 通过标准 |
|---:|---|---|
| 1 | 0xA5 协议 | 实机 MCU CRC 通过、无连续丢帧;`dz2` 链路(tracker state 11 → Target.msg → packet)正确 |
| 2 | PCA 实机 | 倾斜装甲 PnP yaw/距离波动不恶化;OpenVINO 主路径无影响 |
| 3 | R 实机调参 | 旋转目标下曲线与 NIS 合理;watchdog 不异常触发;EKF/UKF 双路径走到新 lambda |
| 4 | 回归 | `/detector/armors`、`/tracker/target`、0xA5 发送、0x5A 接收、`/aiming_point` 全正常 |
| 5 | 录包纪律 | 每项改动前后 rosbag 留档,参数改动记录在案 |
