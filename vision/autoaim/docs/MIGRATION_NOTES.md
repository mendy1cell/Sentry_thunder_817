# MIGRATION NOTES — rm_vision → RP-26AutoAim-Frame 已批准偏差清单

迁移总原则：**算法原样保留、行为等价**，只换骨架。以下 10 项是已知偏差——前 9 项
经计划评审（`.omo/plans/rm-vision-to-autoaim-frame.md`）批准，§10 为 2026-09
迁移后补记（重命名 + 裁判优先敌色）。除这些外，任何与 rm_vision 原行为的差异都
属于回归，须修复或补评审。每项给出：原实现 → 新实现、批准理由、行为影响、落点。

| # | 偏差 | 原实现 | 新实现 |
|---|------|--------|--------|
| 1 | tf2 插值 → 帧时刻姿态快照 | 详见 §1 | 详见 §1 |
| 2 | QoS KEEP_LAST 5 → 1 槽覆写 | 详见 §2 | 详见 §2 |
| 3 | is_start / is_ready 恒 true | 详见 §3 | 详见 §3 |
| 4 | 后端装甲单位深度归一化 | 详见 §4 | 详见 §4 |
| 5 | OpenCV 4.6 读标准 YAML 需补 `%YAML:1.0` 头 | 详见 §5 | 详见 §5 |
| 6 | 0x5E → GimbalState 独立通道 | 详见 §6 | 详见 §6 |
| 7 | 串口 fd 分离 + 共享工具 | 详见 §7 | 详见 §7 |
| 8 | 曝光热调优改 mtime 重载 | 详见 §8 | 详见 §8 |
| 9 | 盲跟遥测话题 → glog | 详见 §9 | 详见 §9 |
| 10 | 敌色语义重命名 + 裁判优先敌色 | 详见 §10 | 详见 §10 |

---

## 1. tf2 插值 → 帧时刻姿态快照（含误差预算）

- **原实现**：`armor_tracker` 经 tf2 MessageFilter + `tf2_geometry_msgs`
  变换，姿态取插值时间戳（含约 6ms 的时间偏移容差）。
- **新实现**：相机插件在打包 `InputFrame` 时非阻塞快照（
  `LatestChannel::try_get_new`）最近一包 0x5A 的 `ECSData`（
  `InputFrame.ecs_data`），跟踪器用它 + 静态外参（`TrackerManager.json` 的
  `gimbal_to_camera_optical`）构建 `camera→odom` 变换。
- **误差预算**：快照残余同步误差 ≤ 1 个串口周期 ≈ 2.5 ms；360°/s 云台最坏
  姿态误差 ≈ **0.9°**，与原 MessageFilter+6ms 偏移方案同量级。
- **可观测性**：TrackerManager 每秒记一行
  `[TrackerManager] frame-ecs sync error: <ms>`（帧时间戳 − 快照时间戳），
  供上车调参。
- **落点**：`src/app_plugin/tracker_manager/`（`RmTrackerManager.cpp` 的
  odom→camera 链）、`src/app_plugin/single_camera_manager/`（快照打包）。

## 2. QoS KEEP_LAST 5 → LatestBuffer/LatestChannel 1 槽覆写

- **原实现**：ROS 2 队列 depth=5（KEEP_LAST），订阅端可消费短历史。
- **新实现**：框架 `LatestBuffer`/`LatestChannel` 只保留 1 槽最新值（拿走即
  清空，写者覆写）。流水线各环节本就是"只关心最新帧"的消费模型，1 槽覆写
  只是去掉了无消费者会丢弃的历史积压。
- **行为影响**：链路任一环节阻塞时下游拿到的是最新数据而非旧积压——与自瞄
  实时语义一致；无算法行为差异。
- **落点**：框架原生 `src/core/utility/threads/`（未改动，仅在此记录语义差）。

## 3. is_start / is_ready 恒 true

- **原实现**：冻结 0x5A 协议无 mode/is_start/is_ready 位，rm_serial_driver
  链路本身也无此门控。
- **新实现**：`ECSData.is_start`、`ECSData.is_ready` 恒 true（ReceiveDecoder
  按"串联拓扑与全局约定"映射表合成）；敌方颜色 = 0x5A `detect_color` 直接
  映射；`mode` 由 `rune_enable` 位推导（0→AutoAim，1→SmallRune 初值，检出
  大符后升 BigRune）。发火门控完全由 PlannerControl 按 rm_vision
  `allow_fire` 逻辑计算，不依赖这两个位。
- **行为影响**：无（原链路等价不存在该门控）。
- **落点**：`src/app_plugin/receive_decoder/src/RmReceiveDecoder.cpp`。

## 4. 后端装甲单位深度归一化

- **原实现**：后端选靶使用 PnP 解算的相机系坐标（米制 3D 位置）。
- **新实现**：后端链只有检测（无 PnP 深度），PlannerControl 以像素质心做
  **单位深度反投影**（`cam_z = 1.0`，`cam_x/cam_y` 为归一化坐标），仅保留
  后端盲跟状态机实际使用的相对量（角度门控/最近装甲比较/距离中心的相对
  排序），不参与发火解算（装甲板弹道在 MCU）。
- **批准理由**：后端盲跟状态机的转移条件只依赖相对比较量（
  rm_serial_driver.cpp 的 rear_lock_rel_yaw_th / 最近装甲保持），单位深度
  归一化不改变这些比较的序关系；绝对距离本就未被下游消费。
- **落点**：`src/app_plugin/fire_control_system/`（`PlannerControl.cpp`
  `makeRearObservations`，文件头有口径说明）。

## 5. OpenCV 4.6 读标准 YAML 需补 `%YAML:1.0` 头

- **原实现**：ROS 2 rclcpp YAML 参数/内参加载不经过 OpenCV FileStorage。
- **新实现**：本机 OpenCV 4.6.0 的 `cv::FileStorage(READ)` 对无 `%YAML:1.0`
  指令头的标准 YAML（相机标定文件均为此格式）抛 "Input file is invalid"。
  修复口径（两处一致）：读入内存，若非 `%YAML` 开头则前置
  `%YAML:1.0\n---\n` 后经 `READ|MEMORY` 打开——标准 YAML 与 OpenCV YAML
  两种格式均兼容。
- **落点**：`src/app_plugin/fire_control_system/include/fire_control/planner_config.hpp`
  （T7，`load_rear_intrinsics`）；`src/app_plugin/detector/src/nn_detector.cpp`
  （T9 收编，`loadCameraInfoYaml`，与 T7 同坑同修）。
- **证据**：`.omo/evidence/task-7-rm-vision-to-autoaim-frame.txt`（独立探针
  复现）；task-9 冒烟含 NNDetector declare OK。

## 6. 0x5E → GimbalState 独立通道

- **原实现**：0x5E（24B 小陀螺云台姿态）与 0x5A 同在 rm_serial_driver 内
  解析，直接写节点内部成员。
- **新实现**：ReceiveDecoder 把 0x5E 解析为独立 `GimbalState` 类型，经
  LatestChannel `gimbal_state` 发布；PlannerControl 订阅之，作为后端盲跟
  状态机的硬门控（`small_yaw_ready`、handoff yaw 用 `big_yaw_abs` /
  `small_yaw_rel`，语义对齐 rm_serial_driver.cpp:566-588,671-688）。
- **行为影响**：无（数据同源同值，仅传输路径从进程内成员改为通道）。
- **落点**：`src/core/app/interface/type/GimbalState.hpp`、
  `src/app_plugin/receive_decoder/`、`src/app_plugin/fire_control_system/`。

## 7. 串口 fd 分离 + 共享工具

- **原实现**：rm_serial_driver 单节点单 fd 同时读写。
- **新实现**：串口分属两个插件——ReceiveDecoder 只读（`O_RDONLY`）、
  SendEncoder 只写（`O_WRONLY`）。termios 单一权威封装在共享工具
  `src/app_plugin/common/serial_port.{hpp,cpp}`：115200 8N1 无流控一次配置、
  非阻塞读写、1Hz 限频重连、USB 重枚举按路径重发现；两侧共用同一重连状态
  机语义，避免双插件各自 `tcsetattr` 冲突与 HUPCL 副作用。
- **行为影响**：协议字节与收发节奏不变；fd 分离在真实设备上的最终验证列
  为上车人工步骤（虚拟串口对已在 smoke 证据链覆盖读写双向）。
- **落点**：`src/app_plugin/common/serial_port.cpp`。

## 8. 曝光热调优改 mtime 重载

- **原实现**：ROS 2 参数服务（`ros2 param set ...`）在线改曝光/增益。
- **新实现**：CameraManager 插件 process() 内 1Hz 限频检查
  `config/plugins/CameraManager.json`（及后端同款）的 mtime，变化即重读并
  应用曝光/增益（ReJson 已支持 mtime 语义）。
- **行为影响**：调优入口从命令行参数服务改为改文件；生效延迟 ≤1s。
- **落点**：`src/app_plugin/single_camera_manager/`（`HikCameraManagerBase`
  的 `tickOneHz`）。

## 9. 盲跟遥测话题 → glog

- **原实现**：`/tracker/rear_debug`（String）与 `/tracker/target` 话题发布
  盲跟状态与选靶结果。
- **新实现**：每次盲跟状态转移即时 `LOG(INFO)` 一行
  （`[PlannerControl][rear] <event>`）；选靶结果 1Hz 限频
  `LOG(INFO)`（`[PlannerControl] selection: source=... tracking=...`）。
  T12 落地后另经 UDP 桥的 SelectedTarget 帧向 ROS 决策侧恢复选靶可观测性。
- **行为影响**：纯可观测性通道变化，无控制行为差异。
- **落点**：`src/app_plugin/fire_control_system/src/PlannerControl.cpp`。

## 10. 敌色语义重命名 + 裁判优先（enemy_color & referee-first，2026-09）

- **原实现**：`ECSData.my_color` 敌方色 = 0x5A `detect_color` 直接映射。字段名
  沿用 vendored lib 的"我方色"约定（语义相反），曾诱发一次红蓝反转 bug
  （HANDOVER_20260827 偏差 9，98eba10）；rm_vision 从不消费裁判 team_color
  参与检测色。
- **新实现**（11cdba0 / 3379a72 / 9f7325c）：
  - 字段更名 `ECSData.my_color` → `enemy_color`（纯重命名，零行为变化；桥上行
    字段同步更名，线字节布局不变）。
  - 裁判优先敌色：mapping.hpp 纯函数 `resolve_enemy_color(detect_color,
    optional<bool> referee_team_color)`——任一 0x5D robot_status 送达我方
    team_color 后，敌色 = `opposite(team)` **覆盖** 0x5A detect_color；此前
    回退 0x5A 直接映射（原行为）。`detect_color_changed` 对裁判驱动的翻转
    同样置位（仅记日志，无跟踪器复位）。
  - MockReceiveDecoder.json 键 `my_color`（敌方色语义）→ `team_color`
    （**我方色**语义），敌色经同一 `opposite()` 原语推导（模拟"裁判已定色"
    稳态）；现值 Red→Blue 翻转以保持出厂检测红行为；旧键静默忽略（缺省我方
    Red）。Mock 另在 referee 通道一次性发布 `RefereeData{team_color}`（受
    switches.json `referee.enable` 门控）。
- **rm_vision 行为等价性**：0x5D 到达前与 rm_vision 完全等价（detect_color
  直接映射）；0x5D 到达后的己方反色覆盖是**有意偏差**——rm_vision 从不消费
  裁判 team_color 参与检测色。
- **风险/观测点**：裁判驱动的敌色翻转经 `detect_color_changed` 仅记一行
  `[ReceiveDecoder] Set detect_color = <0/1>`；Mock 旧键静默忽略已文档化并由
  `MockReceiveDecoderConfig.IgnoresLegacyMyColorKey` 测试覆盖。
- **线不变性**：0xA5/0xA6/桥帧字节布局均不变（桥 type 3 字段更名
  `my_color` → `enemy_color` 仅 C++ 侧，见 docs/BRIDGE_SPEC.md §4）。
- **落点**：`src/app_plugin/receive_decoder/`（mapping.hpp /
  RmReceiveDecoder.cpp / MockReceiveDecoder.cpp / mock_config.hpp）、
  `src/core/app/interface/type/ECSData.hpp`、
  `src/app_plugin/include/bridge_protocol.hpp`。

---

## 附：与偏差无关的装配事实（备忘）

- 串口协议字节级冻结：所有 RX/TX 包结构 `static_assert` 保留（28/24/35/6/10
  与 52/27/24/8B），CRC16 反射 0x8408 init 0xFFFF 不变。
- 插件列表三套：`plugins`（生产）、`debug_armor`（前端链+串口，无后端无桥）、
  `debug_sim`（DebugCameraSource 合成帧源替换双相机，无硬件全链联调）。
  `loading_plugin_list` 默认 `plugins`。
- DecisionBridge（T12）已在生产列表（独立线程组，无 AttachTo）；装配时其曾未提交，
  生产列表先以 `_note_decision_bridge` 键预留说明，T12 提交（84694fb）后即纳入。
- 上车人工步骤（无法在无设备环境自动化）：相机真实出图、双相机前后链对拍、
  串口对发 0xA5 回环、fd 分离在真实 USB 重枚举下的表现。
