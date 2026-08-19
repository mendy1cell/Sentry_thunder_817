# rm_vision_ws 改造交接文档 v2

> 日期: 2026-08-17
> 当前自瞄基底: `/home/ben/VSG/reference/rm_vision_ws`
> 旧自瞄/MCU 协议权威来源: `/home/ben/VSG/sentry_526night (副本)/rm_vision_526`
> 最终整机目标: `/home/ben/VSG/Sentry_thunder_817`（统一工作区根；本 ws 已并入，见 HANDOFF 末尾与 STARTUP.md）
> QD 参考实现: `/home/ben/VSG/reference/QD_Vision2026-main`

本版基于四套代码的实测对照重写。当前只改好独立运行的自瞄包；与 Sentry27 整机的桥接、导航和决策整合明确留到后续阶段，但本计划不再做会阻断整合的协议决定。

## 0. 结论与执行顺序

| 顺序 | 任务 | 优先级 | 结论 |
|---|---|---:|---|
| 1 | 0xA5 目标包对齐 526 冻结协议 (`dz2`, 48B -> 52B) | P0 | 必做。当前上位机发包与真实 MCU 协议不一致。 |
| 2 | PCA 灯条角点修正 `LightCornerCorrector` | P1 | 可做。只作用于传统 detector。 |
| 3 | 测量噪声 R 的 `delta_angle` 自适应 | P1 | 可做。是 QD 思路在直角坐标测量模型上的改编。 |
| 4 | 串口接收缓存/重同步加固 | P2 | 可选。保持线上字节协议不变。 |

原计划的 `TimeSynchronizer`/MCU 时间戳任务不纳入本轮实施，原因见第 5 节。它不是代码移植问题，而是 MCU 固件、协议合同和整机桥接必须同步升级的 protocol v2 工作。

三个 P0/P1 任务相互独立；推荐每项单独编译、录包/实机验证后再继续。

## 1. 已确认的生态约束

### 1.1 MCU 线协议已经冻结

`common/sentry_hardware_bridge/config/mcu_protocol.yaml` 以 SHA256 锁定 526 旧栈的 `packet.hpp`、`crc.cpp` 与驱动行为。协议为 115200 8N1、little-endian、CRC16 reflected `0x8408`（init `0xffff`，末两字节 low/high，覆盖前 `N-2` 字节）。

关键报文如下：

| Header | 名称 | 方向（上位机视角） | 长度 | 备注 |
|---:|---|---|---:|---|
| `0x5A` | `vision_state` | MCU -> PC | 28B | color/reset/rune + roll/pitch/yaw/aim_xyz |
| `0x5E` | `gimbal_state` | MCU -> PC | 24B | 云台状态 |
| `0x5B`-`0x5D` | HP/game/robot | MCU -> PC | 35/6/10B | 裁判与机器人状态 |
| `0xA5` | `vision_target` | PC -> MCU | 52B | 目标 12 个 float，含 `dz2` |
| `0xA4` | `chassis_twist` | PC -> MCU | 27B | 底盘速度 |
| `0xA6` | `rune_command` | PC -> MCU | 24B | 大符角度指令 |
| `0xA3` | `robot_control` | PC -> MCU | 8B | 停止扫描/底盘旋转 |

铁律：本轮不得改变任一包的线上布局、包长、CRC 或 header。以后若要升级协议，必须同时更新 MCU 固件、`mcu_protocol.yaml`、`sentry_hardware_bridge` 和自瞄驱动。

### 1.2 当前基底的真实差异

已对比 `rm_vision_ws` 与 526 的 `packet.hpp`、CRC 和串口驱动：CRC 实现完全一致；接收包也已对齐。唯一线协议差异是当前 `SendPacketVision` 少一个 `float dz2`：

| 文件 | 当前 rm_vision_ws | 526/冻结合同 |
|---|---:|---:|
| `SendPacketVision` | 48B | 52B |
| `dz2` 字段 | 缺失 | `dz` 后的第 12 个 float |
| 0xA5 CRC | 对 48B 计算 | 对 52B 计算 |

这不是兼容性优化，而是现实故障：MCU 若按 52B 取 0xA5，收到 48B 后校验位置错位，目标包会被拒绝并可能造成后续帧失步。

`auto_aim_interfaces/msg/Target.msg` 已有 `dz2`；tracker 在 tracking 时明确执行 `target_msg.dz2 = tracker_->getDz2()`，其中 `getDz2()` 返回 12 维状态的 index 11。因此只缺发送链路。

## 2. 任务一：对齐 526 的 0xA5 目标包

### 2.1 目标

让 `rm_vision_ws` 发出的 `SendPacketVision` 与旧自瞄、MCU 固件及 Sentry27 冻结合同逐字节一致：52B，发送 `r1/r2/dz/dz2` 全部四个几何量。

### 2.2 修改清单

#### A. `src/rm_serial_driver/include/rm_serial_driver/packet.hpp`

在 `SendPacketVision` 中 `float dz;` 后添加：

```cpp
  float dz2;
```

并将断言改为：

```cpp
static_assert(sizeof(SendPacketVision) == 52, "SendPacketVision size changed");
```

字段顺序不得调整。正确顺序为：header、bitfield、`x/y/z/yaw/vx/vy/vz/v_yaw/r1/r2/dz/dz2`、checksum。

#### B. `src/rm_serial_driver/src/rm_serial_driver.cpp`

在 `RMSerialDriver::sendDataVision()` 中，现有：

```cpp
    packet.r1 = msg->radius_1;
    packet.r2 = msg->radius_2;
    packet.dz = msg->dz;
```

紧接着添加：

```cpp
    packet.dz2 = msg->dz2;
```

必须放在 `Append_CRC16_Check_Sum(... sizeof(packet))` 之前。

#### C. 后视盲跟默认 Target

在 `RMSerialDriver::updateRearArmors()` 的 locked-missing 默认目标分支中，现有：

```cpp
  target.radius_1 = rear_target_default_radius_;
  target.radius_2 = rear_target_default_radius_;
  target.dz = 0.0;
```

紧接着添加：

```cpp
  target.dz2 = 0.0;
```

消息默认值也是零，但这里必须显式赋值，确保所有 0xA5 目标来源都完整初始化。

### 2.3 不改的内容

- 所有 RX 包，尤其 `ReceivePacketVision` (`0x5A`, 28B)，不改。
- `timestamp_offset` 保持现有固定偏移逻辑；526 实战栈同样使用 `0.006`。
- 保留当前 rm_vision_ws 新增的 `/cmd_spin` -> `0xA3 robot_control` 发送功能。它在线协议上与冻结合同兼容。

### 2.4 验证

```bash
colcon build --symlink-install --packages-select rm_serial_driver
```

通过标准：

1. `static_assert(sizeof(SendPacketVision) == 52)` 通过。
2. 对同一 `Target`，新包与 526 的 0xA5 报文逐字节相同（动态数据相同前提下）。
3. 实机 MCU 接收后 CRC 正常，云台/火控状态正常更新；不得出现连续 CRC error 或丢帧。
4. `tracking=true` 时 `dz2` 来自 tracker state(11)；后视默认目标 `dz2=0`。

### 2.5 回滚

仅回滚本任务在 `packet.hpp` 和 `rm_serial_driver.cpp` 的字段、断言与两个赋值改动即可；但回滚后将重新与 526/MCU 的 52B 合同不一致，因此仅用于隔离诊断，不应作为部署状态。

---

## 3. 任务二：PCA 灯条角点修正

### 3.1 目标与范围

从 QD 移植 `LightCornerCorrector`。它用灰度 ROI 的 PCA 对称轴和亮度梯度修正传统灯条 `top/bottom`，改善倾斜装甲板的 PnP 位置与 yaw。

只影响 `armor_detector` 传统路径。`armor_detector_openvino` 是独立包，使用网络角点和自己的类型，完全不走本修正器。生产配置通常为 OpenVINO，因此本项是传统 detector 的质量兜底，不应被误认为提升 OpenVINO 主路径。

QD 参考文件实际位于：

- `QD_Vision2026-main/src/rm_auto_aim/armor_detector/include/armor_detector/light_corner_corrector.hpp`
- `QD_Vision2026-main/src/rm_auto_aim/armor_detector/src/light_corner_corrector.cpp`
- QD 的 `Light` 在 `types.hpp`，不是 `armor.hpp`。

### 3.2 新增文件

新增：

- `src/rm_auto_aim/armor_detector/include/armor_detector/light_corner_corrector.hpp`
- `src/rm_auto_aim/armor_detector/src/light_corner_corrector.cpp`

实现直接以 QD 两文件为源，做以下适配后移植：

1. namespace 改为 `rm_auto_aim`。
2. include 改为 `armor_detector/armor.hpp`。
3. 保留 `PASS_OPTIMIZE_WIDTH = 3`、`SCALE = 0.07`、`MAX_BRIGHTNESS = 25`、失败时 `cv::Point2f(-1, -1)` 与 `t.x > 0` 的判断。
4. 保留 PCA 方向归一化和 `axis.y > 0` 时反向，保证 top 搜索沿图像 y 负方向。

`armor_detector/CMakeLists.txt` 已使用：

```cmake
ament_auto_add_library(${PROJECT_NAME} SHARED DIRECTORY src)
```

所以新 `.cpp` 会自动发现，无需 CMake 改动。该包有 `-Wall -Werror`，移植代码必须 warning-clean。

### 3.3 修改 `Light`

文件：`src/rm_auto_aim/armor_detector/include/armor_detector/armor.hpp`。

在成员区中加入：

```cpp
  cv::Point2f axis;
```

在 `Light(cv::RotatedRect)` 构造函数中，`tilt_angle` 计算后、构造函数结束前加入：

```cpp
    axis = top - bottom;
    axis = axis / cv::norm(axis);
```

注：该向量实际是 bottom -> top，不是 top -> bottom；注释应与方向一致。正常检测路径会先过滤退化灯条，避免零长度除法。修正器会把此字段覆盖为 PCA 结果。

### 3.4 Detector 挂接

#### `include/armor_detector/detector.hpp`

加入：

```cpp
#include "armor_detector/light_corner_corrector.hpp"
```

并在 `Detector` 公共成员中加入：

```cpp
  std::unique_ptr<LightCornerCorrector> corner_corrector;
  cv::Mat gray_img;
```

当前无同名成员；已有 `binary_img` 不冲突。

#### `src/detector.cpp`

`preprocessImage()` 改为保存成员灰度图：

```cpp
cv::Mat Detector::preprocessImage(const cv::Mat & rgb_img)
{
  cv::cvtColor(rgb_img, gray_img, cv::COLOR_RGB2GRAY);

  cv::Mat binary_img;
  cv::threshold(gray_img, binary_img, binary_thres, 255, cv::THRESH_BINARY);
  return binary_img;
}
```

在 `detect()` 的 `classifier->classify(armors_);` 后、同一个 `if (!armors_.empty())` 块内加入：

```cpp
    if (corner_corrector != nullptr) {
      for (auto & armor : armors_) {
        corner_corrector->correctCorners(armor, gray_img);
      }
    }
```

数字 ROI 仍用原始角点，满足 QD 的先 extract/classify、后 correct 语义。

差异说明：rm_vision 的 `classify()` 会先擦除低置信度/ignore armor，QD 是 correct 后再 erase。因此这里仅修正幸存 armor；无功能风险且少做无效计算。

#### `src/detector_node.cpp`

`initDetector()` 中 NumberClassifier 建完后加入：

```cpp
  bool use_pca = this->declare_parameter("use_pca", false);
  if (use_pca) {
    detector->corner_corrector = std::make_unique<LightCornerCorrector>();
  }
```

#### `src/rm_vision_bringup/config/node_params.yaml`

在 `/armor_detector.ros__parameters` 下按现有 4 空格缩进加入：

```yaml
    use_pca: true
```

`initDetector()` 只在节点构造期调用，因此切换 `use_pca` 后必须重启 armor_detector；不能指望运行时 `ros2 param set` 立刻创建/销毁修正器。

### 3.5 验证与回滚

```bash
colcon build --symlink-install --packages-select armor_detector
```

对有透视倾斜的录包/相机画面 A/B：比较 `/detector/armors` 的 PnP 距离、yaw 抖动。正对装甲差异很小属正常。

回滚只需 `use_pca: false` 后重启节点；无需删除代码。

---

## 4. 任务三：测量噪声 R 的 delta_angle 自适应

### 4.1 目标

现有 R 由滤波器状态 `|v_yaw|` 驱动，存在状态估计滞后。改为由当前测量的装甲法向与视线夹角驱动：

```text
center_yaw = atan2(ya, xa)
delta_angle = |shortest_angular_distance(center_yaw, armor_yaw)|
scale = 1 + k * log(delta_angle + 1)
```

在本 tracker 中 `z = [xa, ya, za, yaw]`；因此 `atan2(z[1], z[0])` 正是 QD 球坐标测量里的 `center_yaw` 的直角坐标等价物。

### 4.2 已确认前提

- `u_r` 位于 `armor_tracker/src/tracker_node.cpp`，EKF 和 UKF 共用同一个 lambda。
- `u_q` 也使用 `v_yaw`，但其描述过程变化强度，**不改**。
- `angles` 已是 package.xml 依赖，且 `<angles/angles.h>` 已在 tracker_node.cpp 中 include；不要重复添加依赖或 include。
- `filterGetLastNIS()` 已存在；EKF/UKF 都计算 NIS。当前 yaml 使用 `filter_type: "ukf"`，因此必须验证 UKF 路径。

### 4.3 修改

文件：`src/rm_auto_aim/armor_tracker/src/tracker_node.cpp`。

保留：

```cpp
  r_xyz_factor = declare_parameter("ekf.r_xyz_factor", 0.05);
  r_yaw = declare_parameter("ekf.r_yaw", 0.02);
```

用下列声明和 lambda 取代四个 `r_*_vyaw_*` 声明及原 `u_r`：

```cpp
  r_xy_delta_scale_ = declare_parameter("ekf.r_xy_delta_scale", 0.45);
  r_z_delta_scale_ = declare_parameter("ekf.r_z_delta_scale", 0.8);
  r_yaw_delta_scale_ = declare_parameter("ekf.r_yaw_delta_scale", 0.15);
  auto u_r = [this](const Eigen::VectorXd & z) {
    Eigen::DiagonalMatrix<double, 4> r;
    double x = r_xyz_factor;
    double center_yaw = std::atan2(z[1], z[0]);
    double delta_angle =
      std::abs(angles::shortest_angular_distance(center_yaw, z[3]));
    double xy_scale = 1.0 + r_xy_delta_scale_ * std::log(delta_angle + 1.0);
    double z_scale = 1.0 + r_z_delta_scale_ * std::log(delta_angle + 1.0);
    double yaw_scale = 1.0 + r_yaw_delta_scale_ * std::log(delta_angle + 1.0);
    r.diagonal() << std::abs(x * z[0]) * xy_scale,
      std::abs(x * z[1]) * xy_scale,
      std::abs(x * z[2]) * z_scale,
      r_yaw * yaw_scale;
    return r;
  };
```

文件：`include/armor_tracker/tracker_node.hpp`。删除：

```cpp
double r_xy_vyaw_scale_, r_xy_vyaw_thres_;
double r_z_vyaw_scale_, r_z_vyaw_thres_;
```

替换为：

```cpp
double r_xy_delta_scale_, r_z_delta_scale_, r_yaw_delta_scale_;
```

文件：`src/rm_vision_bringup/config/node_params.yaml`。删除四个旧 `r_*_vyaw_*` 参数，新增：

```yaml
      r_xy_delta_scale: 0.45
      r_z_delta_scale: 0.8
      r_yaw_delta_scale: 0.15
```

保留当前基底的 `r_xyz_factor: 2.0e-3` 与 `r_yaw: 4e-2` 作为第一轮 A/B 的基线。

### 4.4 调参边界

QD 原公式的测量是 `[center_yaw, pitch, distance, yaw]`，并把 `log(|delta_angle|+1)` 放在 distance 槽；本任务把它映射到直角坐标 xyz 的乘性 R，是有意改编，不是逐行移植。

526 旧车实测参数可作第二轮参考：`r_xyz_factor: 2.4e-3`、`r_yaw: 2e-2`（其余 Q 参数也与当前基底不同）。不要在改公式同时无证据地整体搬运 Q/R；一次只改一个维度，以 NIS 和录包曲线决定。

4 维测量的一致 EKF/UKF NIS 均值目标约为 4。快速旋转侧视时：

- NIS 长期显著大于 4：R 偏小，增大对应 delta scale 或基准 R。
- 正对目标时抖动大且 NIS 很低：R 偏大，减小基准 R。
- NIS 看门狗（当前阈值 9.49）误触发/漏报：同时检查其窗口和失败率阈值，不要只盯均值。

### 4.5 验证与回滚

```bash
colcon build --symlink-install --packages-select armor_tracker
colcon test --packages-select armor_tracker
```

运行包内已有 `test_ekf`、`test_ukf`、`test_integration`，再用旋转目标录包对比 yaw/距离曲线与 NIS。确认 UKF（当前部署默认）和 EKF 都走到新 lambda。

回滚：恢复旧四个 yaml 参数、旧成员和 tanh `u_r`。`u_q` 不参与回滚。

---

## 5. 不在本轮实施：时间软同步 / TimeSynchronizer

原方案计划在 `0x5A ReceivePacketVision` 的 `aim_z` 后加入 4B `mcu_timestamp`，使包长从 28B 变为 32B。这一方案本轮明确否决。

理由：

1. 526 MCU 协议及 Sentry27 冻结合同都定义 `0x5A = 28B`，没有时间戳字段；32B 帧会被目标 bridge 按长度拒绝。
2. 原文声称“旧固件 mcu_timestamp=0 时自动回退”不成立。驱动按 `sizeof(ReceivePacketVision)-1` 读固定 payload，并按结构体末两字节校验 CRC；新 32B 代码读取旧 28B 帧时，真实 checksum 在错误偏移，`crc_ok` 几乎必为 false。
3. TF、detect_color、reset_tracker、rune_enable 都在 `if (crc_ok)` 内；CRC 失败只记录日志，没有可靠重同步。因此所谓 `mcu_timestamp == 0` 分支根本无法执行。
4. 旧 526 实战栈也使用固定 `timestamp_offset: 0.006`，并未部署该 PLL。

未来 protocol v2 若确有需求，必须按以下完整链路执行：

```text
MCU 固件时间戳定义与采样时刻
  -> 更新 mcu_protocol.yaml / packet metadata / bridge codec
  -> 更新 bridge 的 RX 发布接口
  -> 更新自瞄驱动
  -> 新旧协议版本协商或双格式缓冲解析
  -> 实机时间同步标定
```

若届时移植 QD `TimeSynchronizer`，还必须修复其三个已确认问题：`reset()` 未初始化 `expected_pc_time_`；MCU 重启会被 `diff < -10000` 错判为溢出；端口重连后没有 `time_sync_.reset()`。

### 可选 P2：串口接收鲁棒性

现有 `SerialPort::receive()` 是 `read_some` 语义，可能返回半帧；驱动单字节找 header，CRC 失败只日志。可在**不改任何线上包字节**的前提下改为接收缓冲区：累积到已知包长、CRC 验证、失败后丢弃至下一个合法 header 再重同步。

这是独立可靠性任务，必须用真实串口录包和断帧测试验证，不能与 P0 的 dz2 协议对齐混做。

---

## 6. 未来整合预留（本轮不实现）

> **状态更新（task 9，2026-08）**：本节标注"本轮不实现"的四个整合缝
> 已在统一工作区 `/home/ben/VSG/Sentry_thunder_817` 落地——串口单主
> `sentry_hardware_bridge`（6.1）、`target_adapter` 目标帧适配（6.2）、
> 单一 frame 链（6.3）、`/tovision → 0xA3` 决策到视觉路由（6.4）分别由
> 整合任务 4/6/7/8 完成，统一顶层入口见 `STARTUP.md` §1
> `sentry_bringup.launch.py`（integrated | vision_standalone | sim）。
> 本节保留原计划文字作为溯源。

### 6.1 串口主权

最终 Sentry27 栈中 `sentry_hardware_bridge` 是唯一 MCU writer（合同要求单主，且使用设备锁）。整合时自瞄不得再独占串口。

当前 bridge 只接了 `/control/chassis_cmd_vel` -> `0xA4`，尽管其 codec 已能编码 `0xA5 vision_target`、`0xA6`、`0xA3`，也已能解码 `0x5A/0x5E`。整合阶段需要让 bridge：

1. 接收自瞄 Target/GimbalCmd/RobotControl ROS 话题并编码发送；
2. 将 `vision_state` 与 `gimbal_state` 重新发布为 ROS 话题；
3. 由这些话题替代 rm_serial_driver 的物理串口访问。

本轮保留 `rm_serial_driver`，以便独立自瞄+旧 MCU 联调；其输出已经主要是 ROS 侧行为（TF、参数服务、reset service），未来可迁移。

### 6.2 决策输出适配

目标栈的 `nav_cv_bridge` 订阅：

```text
/tracker/autoaim : interfaces/msg/TrackerOutput
TrackerOutput = Header + GlobalTarget[]{ string id, geometry_msgs/Point position } + tracker_id
```

该消息要求 `base_link` 坐标，随后由 `AutoaimTracker` 融合 `/tracker/radar` 并发布 map 坐标的 `/global_targets` 给 BT。

当前自瞄输出是：

```text
/tracker/target : auto_aim_interfaces/msg/Target
```

其位置在当前自瞄 `odom` 系。整合时新增适配节点：`Target(odom)` -> `TrackerOutput(base_link)`；本轮不改 Topic 或消息类型。

### 6.3 TF 与相机

当前自瞄使用 `odom -> gimbal_link`；目标栈 LIO 拥有 `map -> base_link` 或 `map -> odom -> base_link`。两套 `odom` 语义不能直接合并，后续必须决定 frame rename 或重新挂接链路。

目标栈目前没有 camera/gimbal frame；相机序列号和动态云台外参仍是硬件 BLOCKED 项。本轮自瞄继续带自己的 `rm_gimbal_description` 和相机配置，整合时再把外参纳入 Sentry27 profile。

### 6.4 决策到视觉的控制

BT 未来会发布 `/tovision`（`serial_interfaces/msg/Tovision`，含 `control_mode`、`sight_mode`、`hit_priority[8]`、`expect_spin_degree`、`dishit[8]`）控制目标优先级，且在弹药/比赛阶段条件满足时才允许自动瞄准。当前自瞄不实现此映射；只记录为后续 target-selection 接口。

---

## 7. 总验收清单

| # | 检查项 | 通过标准 |
|---:|---|---|
| 0 | 基线 | 修改前先完整 `colcon build --symlink-install`，记录既有 warning/error。 |
| 1 | 0xA5 协议 | `SendPacketVision == 52B`，字段顺序与 526/frozen contract 一致，MCU CRC 通过。 |
| 2 | dz2 端到端 | tracker state(11) -> Target.msg.dz2 -> packet.dz2；后视默认目标为 0。 |
| 3 | PCA 编译 | `armor_detector` 零新增 warning；`use_pca` 开关须重启生效。 |
| 4 | PCA 实机 | 倾斜装甲的 PnP yaw/距离波动不恶化，传统路径话题正常。 |
| 5 | R 编译与测试 | `armor_tracker` 编译、EKF/UKF/integration 测试通过。 |
| 6 | R 实机 | 旋转目标下曲线与 NIS 合理，NIS watchdog 不异常触发。 |
| 7 | 回归 | `/detector/armors`、`/tracker/target`、0xA5 发送、0x5A 接收和 `/aiming_point` 正常。 |

## 8. 实施前检查表

1. 确认接入的 MCU 固件确实遵循 526 的 52B `vision_target` 合同；若不是，先抓一帧真实 0xA5 再改代码。
2. 分别保存任务 2/3 前后的 rosbag，避免仅凭主观画面调参。
3. PCA 验证要明确使用传统 detector；OpenVINO 生产路径不受该项影响。
4. 不在本轮引入第二个串口节点、第二个 MCU writer、时间戳字段或 Topic/TF 大规模改名。
