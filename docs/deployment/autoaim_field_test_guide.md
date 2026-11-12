# 自瞄实车测试指引

> **2026-11-12 更新:** 旧 ROS 自瞄栈(armor_detector / armor_tracker / rune_* / rm_serial_driver /
> `vision_standalone`)已删除,自瞄改为 `vision/autoaim`(非 ROS),经共享内存连 `hardware_bridge`,
> 启动方式见 `STARTUP.md` §1.2。下文凡涉及这些 ROS 节点/参数/rosbag 话题(`/detector/*`)的步骤
> 仅作历史参考;MCU 线协议约束(第 1 节)仍然有效。

> 原《rm_vision_ws 改造交接文档 v2》(2026-08-17)的后续。
> 交接期三任务(dz2 协议对齐 / PCA 灯条修正 / R 的 delta_angle 自适应)
> 与四项整机整合(串口单主 / target_adapter / frame 链 / tovision 路由)
> 均已落地并入统一工作区,相关施工细节已删除,历史版本见 git。
> 本文只保留实车测试需要的内容:协议约束、实车验证指引、调参边界。

---

## 1. MCU 线协议约束(联调必读)

协议合同以 SHA256 锁定在
`common/sentry_hardware_bridge/config/mcu_protocol.yaml`(源头是 526
旧栈的 `packet.hpp` 与 `crc.cpp`)。

**线格式**:115200 波特、8N1、little-endian;CRC16 reflected
`0x8408`(init `0xffff`,校验值放在包尾两字节 low/high,覆盖前 N-2 字节)。

**报文速查**(方向以上位机视角):

- `0x5A` vision_state —— MCU→PC,28 字节。
  含 color/reset/rune 标志与 roll/pitch/yaw/aim_xyz。
- `0x5E` gimbal_state —— MCU→PC,24 字节。云台状态。
- `0x5B`/`0x5C`/`0x5D` —— MCU→PC,35/6/10 字节。
  裁判系统 HP/比赛/机器人状态。
- `0xA5` vision_target —— PC→MCU,52 字节。
  目标 12 个 float,含 `dz2`(交接任务一已对齐)。
- `0xA4` chassis_twist —— PC→MCU,27 字节。底盘速度。
- `0xA6` rune_command —— PC→MCU,24 字节。大符角度指令。
- `0xA3` robot_control —— PC→MCU,8 字节。停止扫描/底盘旋转。

**铁律**:不得改变任一包的线上布局、包长、CRC 或 header。若要升级
协议,必须**同时**更新 MCU 固件、`mcu_protocol.yaml`、
`sentry_hardware_bridge` 和自瞄驱动——缺任何一件,链路即断。

---

## 2. 实车测试顺序

### 2.1 联调前置

**第一步:确认固件合同。** MCU 固件必须遵循 526 的 52B
`vision_target` 合同。先抓一帧真实 0xA5 比对;若固件还是旧 48B,
先刷固件再跑上位机——否则上位机发 52B、固件按 48B 取 CRC,目标包
被拒且后续帧失步。

**第二步:自瞄联调入口。** 先起 `hardware_bridge`(整机,或只调视觉时
`ros2 launch sentry_hardware_bridge bridge_only.launch.py`),再按 `STARTUP.md` §1.2 起
`vision/autoaim`。串口主权始终在 `sentry_hardware_bridge`,自瞄经共享内存
(`/sentry_b2v`、`/sentry_v2b`)通信,不再有独立开串口的联调模式。

**第三步:录包纪律。** 每项测试前后各录一份 rosbag(话题:
`/detector/armors`、`/tracker/target`、`/aiming_point`),不凭主观
画面下结论。

### 2.2 验证 dz2 端到端(0xA5 链路)

通过标准:

- 实机 MCU 收包 CRC 正常,云台/火控状态正常更新,没有连续 CRC
  error 或丢帧。
- `tracking=true` 时 `dz2` 来自 tracker 状态 index 11(看
  `/tracker/target` 的 `dz2` 字段);后视盲跟默认目标 `dz2=0`。
- 回归项:`/detector/armors`、`/tracker/target`、0x5A 接收全部正常。

失败特征:MCU 端连续 CRC error → 包长或字段序不对。用逻辑分析仪
或串口抓包,对照第 1 节的报文定义逐字节排查。

### 2.3 验证 PCA 灯条修正(传统 detector 路径)

`use_pca: true` 已是默认。**切换该参数后必须重启检测器(armor_detector 已删除,现为 vision/autoaim 的 ThunderDetector)**
——修正器在节点构造期创建,运行时 `ros2 param set` 不生效。

用有透视倾斜的装甲画面做 A/B 对比(各录一份包):

- 通过:PnP 距离、yaw 抖动不劣化。正对装甲差异很小属正常。
- 范围:本修正只作用于传统 detector;OpenVINO 主路径不受影响。

### 2.4 R 的 delta_angle 自适应(实车调参)

当前基线参数(`node_params.yaml`):

- `filter_type: "ukf"`
- `r_xyz_factor: 2.0e-3`,`r_yaw: 4e-2`
- `r_xy_delta_scale: 0.45`,`r_z_delta_scale: 0.8`,
  `r_yaw_delta_scale: 0.15`

调参铁则:

1. **一次只改一个维度**,以 NIS 和录包曲线决定,不无证据整体搬参数。
2. NIS 目标:4 维测量下 EKF/UKF 一致性均值约为 4。快速旋转侧视时:
   - NIS 长期显著大于 4 → R 偏小,增大对应 delta scale 或基准 R;
   - 正对目标抖动大且 NIS 很低 → R 偏大,减小基准 R;
   - NIS 看门狗(阈值 9.49)误触发或漏报 → 同时检查窗口和失败率
     阈值,不要只盯均值。
3. 526 旧车实测参数可作**第二轮**参考:`r_xyz_factor: 2.4e-3`、
   `r_yaw: 2e-2`。其余 Q 参数与当前基底不同,不可一起搬。
4. 回滚:恢复旧四个 `r_*_vyaw_*` yaml 参数与旧成员、tanh 版 `u_r`
   (具体 diff 见 git 历史);`u_q` 不参与回滚。

上车前先过单元测试:

```bash
# armor_tracker 已删除;等价测试在 vision/autoaim:
ctest --test-dir vision/autoaim/build -R 'ekf|ukf'
```

(test_ekf / test_ukf / test_integration 三套都要绿。)

---

## 3. 协议演进备忘(protocol v2)

**时间软同步 / TimeSynchronizer 已否决**,理由存档:给 0x5A 加 4B
时间戳变成 32B 后,旧 28B 帧的 CRC 校验位置错位、`crc_ok` 必为
false,而 TF/颜色/重置逻辑全在 `crc_ok` 分支内,"mcu_timestamp==0
自动回退"根本无法执行。旧 526 实战栈同样只用固定
`timestamp_offset: 0.006`。

未来若确有需求,必须走完整链路,一步不可少:

```text
MCU 固件时间戳定义与采样时刻
  -> 更新 mcu_protocol.yaml / packet metadata / bridge codec
  -> 更新 bridge 的 RX 发布接口
  -> 更新自瞄驱动
  -> 新旧协议版本协商或双格式缓冲解析
  -> 实机时间同步标定
```

若届时移植 QD 的 `TimeSynchronizer`,先修它的三个已知问题:
`reset()` 未初始化 `expected_pc_time_`;MCU 重启会被
`diff < -10000` 错判为溢出;端口重连后没有 `time_sync_.reset()`。

**可选加固**(独立任务,不与任何协议改动混做):串口接收从
`read_some` 语义改为缓冲区累积 + CRC 验证 + 失败后丢弃至下一合法
header 重同步。线上字节不变;必须用真实串口断帧测试验证。

---

## 4. 实车总验收清单

按顺序过,全绿才算自瞄部分完成:

1. **0xA5 协议**:实机 MCU CRC 通过、无连续丢帧;dz2 链路
   (tracker 状态 11 → Target.msg → 串口包)正确。
2. **PCA 实机**:倾斜装甲 PnP yaw/距离波动不恶化;OpenVINO 主路径
   无影响。
3. **R 实机调参**:旋转目标下曲线与 NIS 合理;watchdog 不异常触发;
   EKF/UKF 双路径都走到新 lambda。
4. **回归**:`/detector/armors`、`/tracker/target`、0xA5 发送、
   0x5A 接收、`/aiming_point` 全部正常。
5. **录包纪律**:每项改动前后 rosbag 留档,参数改动记录在案。
