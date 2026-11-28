# AutoAim_Thunder_826 · 2027 赛季自瞄系统

> 内蒙古科技大学 THUNDER 战队 2027 赛季视觉自瞄——插件式 C++ 框架，无 ROS。
> 分支 `feat/gen2-single-net-detector` 为当前开发主线。

## 1. 这套系统是什么

一套完整的 RM 自瞄：**双海康相机取流 → 前后两条检测链（gen2 单网络）→ EKF/UKF 目标跟踪 → 前后选靶与发火决策 → 冻结串口协议下发**，外加大符打击（legacy / power_rune 双引擎可切换）和面向导航决策层的 UDP 桥。

骨架来自 RP-26AutoAim-Frame 插件框架：稳定的运行时、插件接口和 `Context` 通信网络抽成 `src/core`，全部业务实现拆成可独立编译、动态加载、配置替换的插件。这个设计源于区域赛后对多人协作痛点的复盘——算法、设备驱动与通信逻辑解耦后，成员可并行开发、快速回滚，不同兵种的算法模块也能快速复用。没有采用 ROS：赛事场景下更看重轻量化、低耦合和自瞄链路延迟的可控性。

算法底盘从 rm_vision_ws（ROS2）按"算法原样保留、行为等价"纪律整体迁移（13 任务、9 项批准偏差，见 [docs/MIGRATION_NOTES.md](docs/MIGRATION_NOTES.md)），此后完成 gen2 检测器升级与大符 power_rune 双引擎接入（见 [docs/POWER_RUNE_INTEGRATION.md](docs/POWER_RUNE_INTEGRATION.md)）。

## 2. 系统总览

```text
                         ┌────────────────────────── 串口 /dev/ttyACM0 ──────────────────────────┐
                         │  RX: 0x5A姿态/0x5E云台/0x5B-0x5D裁判        TX: 0xA5目标/0xA6大符/0xA4/0xA3 │
                         └────┬──────────────────────────────────────────────▲──────────────────┘
                              │ ReceiveDecoder                                │ SendEncoder
                              │ (ecs/control/referee/gimbal_state 通道)       │ (fire)
                              │                                               │
  FrontCameraManager ─image_front→ ThunderDetector ─nn_front→ TrackerManager ─track→ PlannerControl
  (海康 DA9047663)              (Infantry-v8n)        (EKF/UKF 12维,          (前后选靶+发火+大符
       ↑ ECS姿态快照                                     rune_engine 双引擎)     rune_cmd 映射)
       │                                                       ▲
  RearCameraManager ─image_rear─→ RearThunderDetector ─nn_rear──┘ (盲跟，不过跟踪器)

  DecisionBridge ⇄ UDP ⇄ ros_bridge/rm_frame_bridge（独立进程，colcon 构建，对接导航决策）
```

**生产线程组**（`config/runtime_config.json` 的 `plugins` 列表，9 插件 6 组）：

| 线程组 | 插件 | 组内阻塞点 |
|---|---|---|
| 1 | ReceiveDecoder | 非阻塞读串口 |
| 2 | FrontCameraManager + ThunderDetector(AttachTo) | 相机取帧 |
| 3 | RearCameraManager + RearThunderDetector(AttachTo) | 相机取帧 |
| 4 | TrackerManager | nn_front wait_pop |
| 5 | PlannerControl + SendEncoder(AttachTo) | track wait_pop |
| 6 | DecisionBridge | UDP recv（50ms 超时） |

## 3. 核心特性

- **双相机前后链**：前后独立检测链；后端检测结果**不经过跟踪器**直达选靶（盲跟语义）
- **12 维 EKF/UKF 跟踪**：整车状态 + 装甲切换 + NIS 监护，gtest 从 rm_vision 原样移植
- **大符双引擎**：`rune_engine` 配置键切换 `legacy`（rm_vision 血统 EKF+迭代弹道）与 `power_rune`（语义轮廓 + Chamfer 位姿 + LM-IRLS + RK4 弹道拦截），默认 legacy 随时可回滚
- **字节级冻结串口协议**：与 MCU 的契约，CRC16 反射 0x8408，115200 8N1

| Header | 方向 | 包 | 字节 | 内容 |
|---:|---|---|---:|---|
| 0x5A | MCU→PC | vision_state | 28 | 敌方色/复位/rune_enable/手动选靶(bit3 重锁, bit4 左, bit5 右；`switches.json` target_select 门控) + 云台姿态 |
| 0x5E | MCU→PC | gimbal_state | 24 | 小陀螺云台姿态（后端盲跟硬门控） |
| 0x5B/0x5C/0x5D | MCU→PC | 裁判系统 | 35/6/10 | 血量/比赛/机器人状态 |
| 0xA5 | PC→MCU | vision_target | 52 | 12 维目标状态（含 dz2，对齐 new404 MCU 弹道解算），装甲弹道在 MCU；byte1 位域双方言（见表下注） |
| 0xA6 | PC→MCU | rune_command | 24 | 大符 yaw/pitch/diff/distance/fire_advice |
| 0xA4/0xA3 | PC→MCU | chassis/control | 27/8 | 底盘速度/停止扫描 |

- **0xA5 byte1 双方言**（多车部署，开关键 = `config/switches.json` 的 `dialect`，启动时 SendEncoder 打印当前方言）：`sentry`（thunder_sentry_new404 usb_task.h）= tracking(bit0)/allow_fire(bit1)/id(bits2-4)/armors_num(bits5-7)；`warehouse`（thunde_warehouse_2025 Usart_task.h）= tracking(bit0)/id(bits1-3)/armors_num(bits4-6)、bit7 恒 0、**无 allow_fire 位**（PC 不发火控决策，发火逻辑在 MCU 侧）。其余 50 字节（header + 12 float 含 dz2 + CRC16）两方言完全相同；warehouse 车 MCU 固件需同步扩 52B 后方可部署该方言。

- **UDP 决策桥**：框架本体零 ROS 依赖；ROS 侧 `ros_bridge/` 独立进程双向桥接（[docs/BRIDGE_SPEC.md](docs/BRIDGE_SPEC.md)）
- **foxglove 可视化**：`config/visualize.json` 开关系统（总闸 + 每话题热重载开关）管控图像流/检测指标/PnP 解算/3D 场景，经内置 websocket server 发布，见 [docs/STARTUP.md](docs/STARTUP.md)
- **19 项 ctest**：协议回环、跟踪映射 golden、检测打包、大符双引擎各链路全覆盖

## 4. 目录结构

```text
AutoAim_Thunder_826/
├── src/core/                 # 框架本体：插件接口/Context/class_loader/runtime 调度
│   └── utility/              # time/threads/config_loader/transform_tools/foxglove/logger/img_viz
├── src/app_plugin/           # 全部业务插件（见 §5）
├── third_party/              # NNdeployment(推理库) · power_rune(大符算法,上游SHA 7181abb) ·
│                             # Sophus-src+sophus-install · flatbuffers-headers
├── models/                   # Infantry-v8n(装甲) · Rune-v8n(大符) · mlp+label(经典检测器)
├── config/                   # runtime_config.json + plugins/*.json + 相机内外参 + power_rune.json
├── tests/                    # 19 项 gtest/ctest
├── docs/                     # 全部文档（见 §9）
├── ros_bridge/               # ROS 侧 UDP 桥（独立 colcon 工程，可选构建）
├── scripts/                  # use_profile/smoke/run_once/pty_serial_harness/bridge_e2e/自动启动
├── output/                   # 统一构建产物（app + 全部 .so + models/）
└── CMakeLists.txt            # 顶层装配入口
```

## 5. 插件与话题台账

**生产插件**（`plugins` 列表，与 `*_thunder` 别名等价）：

| 插件 | 职责 | 关键配置 |
|---|---|---|
| ReceiveDecoder | 串口 RX 解析 → ecs/control/referee/gimbal_state 通道 | ReceiveDecoder.json（设备路径） |
| FrontCameraManager / RearCameraManager | 海康取流 + ECS 姿态快照打包 InputFrame | CameraManager.json（序列号/曝光/ROI） |
| ThunderDetector / RearThunderDetector | gen2 单网络检测（OpenVINO，auto 后处理） | ThunderDetector.json（模型/设备/阈值） |
| TrackerManager | 装甲 EKF/UKF；rune_engine=power_rune 时改走 process_power_rune | TrackerManager.json（滤波/外参/rune_engine） |
| PlannerControl(FireControlSystem) | 前后选靶/发火；大符 get_rune_data→0xA6 映射 | PlannerControl.json（盲跟参数/rune_engine） |
| SendEncoder | 0xA5/0xA6/0xA4/0xA3 编码下发 | SendEncoder.json |
| DecisionBridge | 框架侧 UDP 桥（referee/ecs 上行，chassis_cmd 下行） | DecisionBridge.json |

**话题常量**（`src/app_plugin/include/plugin_topics.hpp`，编译期单一事实来源，禁用空 topic）：

| Topic | 类型 | 链路 |
|---|---|---|
| image_front / image_rear | LatestBuffer | 相机 → 检测 |
| nn_front | LatestBuffer | ThunderDetector → TrackerManager |
| nn_rear | LatestBuffer | RearThunderDetector → PlannerControl（**铁律：任何情况下不得被 TrackerManager 消费**） |
| track | LatestBuffer | TrackerManager → PlannerControl |
| fire | LatestBuffer | PlannerControl → SendEncoder |
| ecs / control / referee / gimbal_state | LatestChannel | ReceiveDecoder 广播 |
| chassis_cmd | LatestBuffer | DecisionBridge → SendEncoder |

**新增插件七步**：`src/app_plugin/<name>/` 建目录 → 继承 core 接口 → 实现 `process(Context)` → `REGISTER_PLUGIN` 注册 → CMake 出 SHARED 库 → 链 `app_interface_lib + class_loader_lib` → runtime_config.json 加 name/library（可选 AttachTo）。初始化纪律见 `src/app_plugin/README.md`（declare 内解析校验配置 fail-fast；驱动装载放首次 process 且 try/catch 包裹）。

## 6. 构建与运行

### 6.1 依赖

| 依赖 | 版本 | 获取方式 |
|---|---|---|
| Ubuntu / GCC | 22.04 / 11+（C++20） | 系统 |
| CMake | ≥ 3.22 | 系统 |
| OpenCV | ≥ 4.6（实测 4.6.0） | `apt install libopencv-dev` |
| Eigen3 / Ceres | 3.4 / 2.x | `apt install libeigen3-dev libceres-dev` |
| glog / Boost | 0.4+ / 1.74+ | `apt install libgoogle-glog-dev libboost-all-dev` |
| OpenVINO | 2025.4.0 | Intel APT 源；**默认路径写死 `/opt/intel/openvino_2025.4.0`**（`CMakeLists.txt:45`），装在别处需传 `-DOpenVINO_DIR=...` |
| Sophus | 1.22.10 | **随仓**（third_party/Sophus-src 构建引导） |
| HikSDK | — | **随仓**（amd64/arm64 预编译，按架构链接） |
| NNdeployment / power_rune / foxglove | — | **随仓**（third_party/，MIT） |

完整环境配置与上车清单见 [docs/RUNTIME_ENV.md](docs/RUNTIME_ENV.md)。

### 6.2 三条命令从零到跑

```bash
# 1. 配置 + 构建（统一产物输出到 output/）
cmake -S . -B build -DCMAKE_BUILD_TYPE=Release
cmake --build build --parallel 2

# 2. 测试（19 项应全绿）
ctest --test-dir build --output-on-failure

# 3. 运行（读取 config/runtime_config.json，按 loading_plugin_list 加载）
./output/app
```

无相机/无串口环境启动不会崩溃：插件按 1Hz 限频重试并 WARN，属正常日志。

### 6.3 profile 切换玩法

`config/runtime_config.json` 内置多套插件列表，`loading_plugin_list` 键决定加载哪套（或直接用 `scripts/use_profile.sh <name>`）：

| profile | 相机 | 串口 | 用途 |
|---|---|---|---|
| `classic_smoke`（**默认**） | 真实（前视） | 真实 | **出厂/冒烟默认**：经典检测全链（免 gen2 网络，无桥） |
| `plugins`（= `plugins_thunder`） | 真实×2 | 真实 | **生产/上车** |
| `debug_armor`（= `_thunder`） | 真实×2 | 真实 | 前端链+串口调试，无后端无桥 |
| `debug_sim`（= `_thunder`） | DebugCameraSource 合成帧 | 真实 | 无相机联调（有 MCU） |
| `debug_no_serial`（= `_thunder`） | 真实×2 | MockReceiveDecoder | 台架调试（无 MCU） |
| `debug_sim_no_serial` | DebugCameraSource 合成帧 | Mock(rune_enable=true) | **无硬件全链联调** |

`classic_smoke` 是当前 `loading_plugin_list` 的默认提交值（改配置用 `scripts/use_profile.sh classic_smoke`）。链上 6 插件 4 线程组：ReceiveDecoder → CameraManager + ClassicDetector(AttachTo) → TrackerManager → PlannerControl + SendEncoder(AttachTo)。其中 **ClassicDetector**（OpenCV 灯条 + MLP 分类经典检测器，`config/plugins/ClassicDetector.json`，mlp.onnx 模型）与 ThunderDetector 声明相同的 `image_front→nn_front` 话题，可互换——用它在不依赖 gen2 单网络的前提下跑通真实串口+真相机的全链冒烟；需要 gen2 检测器请切回 `debug_armor`/`debug_no_serial` 等 `_thunder` 链。

无硬件联调示例（大符 power_rune 链路验证的既定路径）：

```bash
scripts/use_profile.sh debug_sim_no_serial
# 并将 TrackerManager.json 与 PlannerControl.json 的 rune_engine 同改为 "power_rune"
# （两文件必须同值，否则 PlannerControl 启动断言直接中止）
timeout 10 ./output/app        # 退出码 124 = 正常被超时杀掉；日志应无 FATAL
# 调完恢复：rune_engine 改回 "legacy"，scripts/use_profile.sh debug_no_serial
```

注意：`debug_no_serial` 下 Mock 造包 `rune_enable:true`，接真实相机时链路进大符模式——台架调装甲链请把 `config/plugins/MockReceiveDecoder.json` 的该键改回 `false`。

## 7. 配置体系

- `config/runtime_config.json`：插件列表/加载顺序/线程组（AttachTo）；内置 `thunder_warehouse` 列表（warehouse 车生产，见 §6.3 与 docs/STARTUP.md §7.1）
- `config/switches.json`：多车部署开关——`dialect`（协议方言，启动时读取，非法值启动即中止）+ `modules.<模块>.<键>` 功能开关（热重载，缺省=开；首批：`referee.enable`）
- `config/visualize.json`：可视化总开关/每话题开关（0/1 整数；enable 与 modules 热重载，OpenCV 窗口与端口启动一次性读取）
- `config/plugins/<REGISTER 名>.json`：每插件一份参数（缺失必填键 = 启动干净中止）；曝光/增益支持 mtime 热重载（≤1s 生效）
- `camera_info.yaml` / `camera_info_rear.yaml`：前后相机内参（前端为 AOI 裁剪帧口径）；云台→相机外参在 TrackerManager.json `gimbal_to_camera_optical`
- **大符配置权威**：`rune_engine=legacy` 时弹道参数以 TrackerManager.json `rune` 块为准（PlannerControl 启动交叉断言）；`=power_rune` 时以 `config/power_rune.json` 为准（内参为裁剪帧 cy−112 口径、弹速 28.0、gimbal_bias 标定种子）
- 串口协议帧结构/字段序/CRC 为编译期常量，**不提供**逐字段配置入口（防漂移）；唯一例外是 0xA5 byte1 位域按 `switches.json` 的 `dialect` 在两套 MCU 方言间整体切换（sentry/warehouse，见 §3 协议表注）

调参手册见 [docs/TUNING_GUIDE.md](docs/TUNING_GUIDE.md)。

## 8. 测试

19 项 ctest 覆盖：协议层（protocol/receive_decoder/tx_encode/rune_loopback）、检测打包（thunder_detector/classic_detector/camera_config）、跟踪（ekf/ukf/integration/tracker_mapping/target_selector）、大符双引擎（rune/rune_tf/rune_power_mode）、UDP 桥（bridge_protocol/bridge_loopback）、开关/可视化配置解析（switch_config/viz_config）。

```bash
ctest --test-dir build --output-on-failure   # 一条命令全量
```

脚本级验证：`scripts/smoke.sh`（冒烟）、`scripts/negative_topic_test.sh`（话题接线负面测试）、`scripts/bridge_e2e.sh`（桥端到端）、`scripts/pty_serial_harness.sh`（串口回环）。

## 9. 文档导航

| 文档 | 内容 |
|---|---|
| [docs/STARTUP.md](docs/STARTUP.md) | 上机启动步骤、foxglove 接入、无串口两步启动 |
| [docs/RUNTIME_ENV.md](docs/RUNTIME_ENV.md) | 运行环境依赖、OpenVINO/OpenCV 安装、上车环境清单 |
| [docs/TUNING_GUIDE.md](docs/TUNING_GUIDE.md) | 曝光/滤波/选靶/大符调参手册 |
| [docs/ESTIMATOR_RECORDING.md](docs/ESTIMATOR_RECORDING.md) | 估计器 MCAP 采集开关、分段与容量限制 |
| [docs/MIGRATION_NOTES.md](docs/MIGRATION_NOTES.md) | rm_vision 迁移史与 9 项批准偏差（行为等价权威） |
| [docs/POWER_RUNE_INTEGRATION.md](docs/POWER_RUNE_INTEGRATION.md) | power_rune 接入偏差表 + **7 项上车核对清单**（轴序/符号/内参/弹速/MCU distance/A-B 对打/大符收敛） |
| [docs/PROTOCOL_404_ALIGNMENT.md](docs/PROTOCOL_404_ALIGNMENT.md) | 现行串口协议权威（对齐 new404：52B 0xA5 / 0x5A bit2 语义 / 9 包核对表） |
| [docs/WAREHOUSE_UPGRADE_PLAN.md](docs/WAREHOUSE_UPGRADE_PLAN.md) | warehouse 车下位机对齐本系统的 MCU 升级计划（52B 跟进/referee/在线检测） |
| [docs/BRIDGE_SPEC.md](docs/BRIDGE_SPEC.md) | UDP 决策桥协议规范 |
| [docs/HANDOVER.md](docs/HANDOVER.md) / [HANDOVER_20260827.md](docs/HANDOVER_20260827.md) | 交接文档（gen2 收尾、遗留项台账） |
| [docs/UPGRADE_PREP.md](docs/UPGRADE_PREP.md) | gen2 升级准备记录（历史） |
| `src/core/README.md` · `src/app_plugin/README.md` | 框架约定、插件初始化纪律（G8/G13 错误契约） |

## 10. 血统与上游

- **骨架**：RP-26AutoAim-Frame（git 远端 `legacy-frame`，**push 已禁用**——上游只读参照）
- **算法底盘**：rm_vision_ws 整体迁移，行为等价纪律与全部偏差见 MIGRATION_NOTES.md
- **推理**：third_party/NNdeployment（MIT，vendored）承载 gen2 单网络前后处理
- **大符新引擎**：third_party/power_rune（MIT，上游 SHA `7181abb`，零源码偏离，登记于其 THIRD_PARTY_NOTICE.md）
- gen1→gen2 检测器切换的完整记录见 docs/HANDOVER.md（回滚锚点 tag `gen1-baseline`）

## 11. 许可与第三方

自有代码 MIT（LICENSE）。随仓第三方及其许可证：

| 组件 | 位置 | 许可证 | 用途 |
|---|---|---|---|
| NNdeployment | third_party/NNdeployment | MIT | OpenVINO 推理与前后处理 |
| power_rune | third_party/power_rune | MIT（上游 RobotPilots） | 大符算法（观测精修/位姿/运动/弹道/火控） |
| Sophus | third_party/Sophus-src | MIT | SE(3) 位姿 |
| foxglove SDK | src/core/utility/foxglove | MIT | 可视化 |
| HikSDK | src/app_plugin/single_camera_manager/hikSDK | 海康威视 EULA | 相机驱动（勿升级） |
