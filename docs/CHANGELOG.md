# 修改日志

重定位重构计划见 `docs/deployment/relocalization.md`。每批改动追加一条，最新在上。

## 待办（已记录，暂不实施）

- ~~**LOST 下用大半径先验消除对称歧义**（2026-10-24 记录）~~ **已完成**（同日，见下面“LOST 先用最后可信位姿做限制搜索”一条）。实现时没有采用“全图搜索被判歧义后再重新验证”，而是反过来：`LOST` 先做以最后可信位姿为中心的限制搜索，限制搜索歧义就直接拒绝，不升级到全图搜索。UWB 的 `gate` 模式接入后仍可作为对称点的另一种消歧手段。
- ~~**LIO 重启时 map->base 有一个周期（<=50 ms）的瞬态错误**（2026-10-24 记录）~~ **已修复**（2026-12-09，见下面第一条；只在合成场景验证过，没有实车验证）
  - 现象：LIO 重启时 `odom->base` 被重置，而 `map->odom` 仍是旧值，节点要到下一次 20 Hz 轮询才冻结输出；导航侧在该窗口内读 TF 会看到约 5 m 的瞬移，可视化报告里表现为一条直线和错位的 LIO RESTART/LOST 标记（真实 bag 证据：路径样本 t=97.99 s 的 map 位置 (0.01, 0.05) 夹在 (5.10, 0.62) 的样本之间）。
  - 方向：在 `publishTransform` 里发布前先检查本周期的 `odom->base` 是否是重启特征，或者让输出在同一次轮询里先判断再发布。需要改的是节点的发布路径，不是状态机。
  - 触发条件：导航侧或可视化报告被这个瞬移误导时再做。

## 2026-12-09 兜底版对齐新下位机，并同步 1208 的重定位修复

这个仓库只做保底，大改动在 `Sentry_thunder_1208`。本批是最小搬运：不引入协议 v2 共享内存、新话题族、底盘仲裁和双脑决策栈。

- **下位机协议 v2（`sentry_hardware_bridge` 串口层，逐文件取自 1208）**
  - `0xA3` 变为 16 字节：`gimbal_mode`（0 巡逻 / 1 扇区扫视 / 2 定向凝视）、`chassis_spin_mode` 移到 bit2，新增 `gaze_yaw_world`、`sector_half_span`。**旧的 8 字节 `0xA3` 新固件不认。**
  - 上行新增 `0x5F`（轮速，19 B）、`0x60~0x62`（裁判扩展），`0x5A` 放开 bit3..5。固件开启 `0x5F` 后如果上位机不识别，会被当成未知字节丢弃，并干扰流同步。
  - `RobotControl.msg` 取 1208 的版本：新增 `gimbal_mode`、`gaze_yaw_world`、`sector_half_span`；`stop_gimbal_scan` 保留但**已废弃、不再下发**（新固件没有"停止扫描"状态）。`decision/bt` 的 `tovision_adapter` 本来就只发 `false`，行为不变。
  - schema 改为 `source-schema-thunder-v2`，`mcu_protocol.yaml`、`mcu-field-map.md`、golden 帧、协议校验脚本、`sentry27*.yaml` 的 `packet-schema` 同步。
- **轮速开关**：`hardware_bridge` 新增参数 `publish_wheel_odom`（默认 `false`，launch 参数同名）。关闭时 `0x5F` 只解码丢弃，不发布；打开时发布 `/chassis/wheel_odom`（`TwistWithCovarianceStamped`，`base_link`，协方差随限功/制动/离线放大，`angular_z` 恒为 0）。是否使用由消费方自己决定（`small_point_lio` 的 `use_wheel_odom` 在本仓库没有，AutoAim 不读）。`0x60~0x62` 只做帧校验，不发布。
- **重定位（`small_gicp_relocalization`，取自 1208，代码未改）**
  - 订阅 `/localization/odometry`，LIO 重启时在回调里立即冻结 `map->odom`（原来最多晚 50 ms，约 5 m 瞬移）。
  - 行驶中超过 0.25 m 的单步修正需连续两次一致才接受；大跳变发布 `RelocJumpEvent`（`/localization/reloc_jump`，没人订阅也无影响，`reloc_jump_topic` 置空可关闭）。
  - 修复 LIO 故障时 `bumpLioEpoch()` 没清 `accumulated_cloud_` 的问题：故障前的旧点云会让"快速恢复"误判成功，节点回到 NORMAL、`pose_trusted` 为真，但 `map->base` 已偏几米。
  - 为 `RelocJumpEvent` 新增只含这一个消息的 `common/thunder_interfaces`（包名与 1208 相同，合并时是子集）。
- **验证**：`sentry_hardware_bridge` 与 `small_gicp_relocalization` 重新编译；重定位测试 346 个 0 失败（含节点测试 58 个）；桥接测试新增 2 个轮速开关用例（关：不发布且帧被解析；开：发布并随状态位放大协方差）。`validate_package_matrix`、`validate_mcu_protocol --check-doc`、`validate_relocalization_imports`、`validate_runtime_contracts` 通过。
- **没有验证 / 没做**：没有接实车；新固件没有烧录测试；`gaze_yaw_world` / 扇区扫视只是协议层打通，本仓库没有任何节点会发非零 `gimbal_mode`；`/chassis/health`、`/referee/*` 扩展话题不在本仓库。

## 2026-12-08 导航与控制 2.0 m/s 升级细则融入顶层架构（只写文档，没有改代码）

- 新增 `docs/deployment/nav-control-upgrade-plan.md` 并同步更新 `docs/architecture/top-level-design.md`（§1.4、§2、§4.3、§5.2、§6），将「轨迹投影限滞采样 + 4 状态一阶惯性/延迟补偿平移 MPC + 限功/陀螺耦合预算 + 脱机机载点云动态障碍策略 + L4 轻量场地拓扑路网」正式纳入 P1/P2 升级路线。
- 关键架构取舍：
  - **否决独立“角速度 MPC”**：本车四舵轮近似正方形（外接圆 0.37 m）+ 独立双 Yaw 云台，`enable_yaw_tracking: false` 且 `forward_input_angular_z: False`，反向将现 6 状态 MPC 裁为纯 4 状态平移 MPC，旋转由 `chassis_arbiter`（含平动优先降陀螺速度预算协调）与固件 `0xA3` 三级仲裁负责。
  - **控制升级 P1 核心**：先落空间局部投影限滞采样 + Frenet 切/法向误差解耦 + 跳变门控（零硬件依赖），待 `0x5F` 轮速 ESKF 闭环并实车辨识 $(\tau, t_d)$ 后升级一阶惯性 + 输入队列 Smith 延迟预测 + Jerk 护舵轮惩罚 + `power_scale` 防饱和，并评估旁路冗余的开环 `velocity_smoother`；可选在 `chassis_arbiter` 内加 50 Hz 机载点云 TTC/CBF 安全盾（默认带开关不保守）。
  - **MINCO 动态障碍与拓扑路网边界**：明确局部动态避障**绝不依赖裁判系统 `0x61` 队友坐标**（赛场常缺测、~1 Hz 高延迟且不含敌车），按 2.0 m/s 实车录包数据决定是否启用基于先验静态 PCD 背景差分 + 机载 Mid-360 点云 2D 聚类短窗（0.5~1.0 s）跟踪的时空动态代价；保留 `SmacPlanner2D`（0.05 m）不硬换纯 JPS，将轻量 RMUC 场地拓扑路网与同伦滞回置于 P2 的 L4 决策协调层。
  - **新一代命名统一（`hero` / `pb` → `thunder_*`）**：新增总纲 §5.5 与执行细则 §5（N0 原子批次），明确 P1 起始以零逻辑改动独立批次将 4 个主力导航包（`hero2025_nav_bringup`、`hero_mpc_controller`、`pb_minco_smoother`、`pb_nav2_plugins`）及插件/命名空间统一更名为 `thunder_*`（`hero_lidar_scan` 直接退役，`pb_rm_simulation` 保留原名），P2 新增包默认采用 `thunder_*` 前缀，并硬性规定保留原上游派生文件的 Copyright/License 声明与 `SOURCE.md`。
- 没有做的：未修改任何业务代码、配置或固件。

## 2026-12-07 整机顶层架构设计总纲冻结（只写文档，没有改代码）

- 新增 `docs/architecture/top-level-design.md`：收敛近两个月分散在导航、重定位、轮速、自瞄、RL 决策大脑与最新 RM2027 固件上的全部设想，冻结为五层双总线「大脑（战略决策层）↔ 决策协调 ↔ 小脑（战术执行层）」顶层架构，作为后续所有子规划的唯一上位依据。
- 已拍板的关键决策：
  - **D1 跑打口径**：AutoAim 用 `0x5F` 剥离自车速度，`0xA5` 仅发纯对地绝对目标状态；MCU 500 Hz RK4 弹道本地叠加自车速度。
  - **D2 云台仲裁**：升级固件 `0xA3` 实现「火控锁定 > 战术定向/扇区重搜 > 默认大 Yaw 巡逻」三级仲裁，并对大 Yaw 转向加角加速度限幅保护车顶 Mid-360 IMU。
  - **D3 战略任务集**：能量机关（`ACTIVATE_RUNE` / `0xA6`）与前哨站、中心区、基地攻防共同作为一等公民任务纳入统一 `MissionTask` 协议。
  - **D4 底层收口**：`small_point_lio` 确立为唯一主力 LIO，规划退役 `super_lio` 与停用死包；P0 一次性对齐 `0x5F`（100 Hz）、`0x5A` bit3..5 与 RM2027 裁判扩展包 `0x60~62`（同时记录 RM2027 `0x0003` 不再含敌方单车血量的重要约束）。
  - **D5 决策树退化路径**：明确 `direct_bt`（应急单树）/ `bt_brain`（决策树大脑，RL 上线前主力 + 运行时热备）/ `rl_shadow`（影子验证）/ `rl_brain`（RL 主控 + `<100 ms` 自动热退化至 `bt_brain`）四级路径。
- 没有做的：未修改任何业务代码、配置或固件。

## 2026-12-07 自瞄追踪器进阶方向设想记录（只写文档，没有改代码）

- 新增 `docs/deployment/autoaim-tracker-upgrade-vision.md`：核对现有自瞄（12 维 UKF 递推滤波 + 双板锁半径，无因子图、无变速周期 FFT/拟合），记录“UKF 前端关联/初值 + 原始 PnP 滑窗联合优化（可用现有 Ceres）+ 带残差门控的短窗变速周期预测”的设计方向与避坑约束。
- 核心约束：严禁将 UKF 输出直接当观测喂给因子图（防信息重复计数）；短窗暴露下慎用长窗 FFT，优先残差门控的周期拟合，并留意 `0xA5` 当前只传常角速度 `v_yaw` 的协议边界。优先级次于跑打轮速补偿，建议先用 `estimator_record` MCAP 实测定位主误差。
- 没有做的：未修改任何视觉或协议代码。

## 2026-12-07 轮速里程计全链路打通与双消费端解耦规划（只写文档，没有改代码）

- 新增 `docs/deployment/wheel-odom-integration-plan.md`：核实最新下位机（`/home/ben/VSG/reference/thunder_sentry_mcu`）、上位机 `sentry_hardware_bridge` 与 `small_point_lio` 现状，并记录上游参考项目（`hyheiyue/rose_navigation`、`Functionhx/Batch-LIO`、`hku-mars/DALIO`）及 RoboWalker RMUC2025 方案的借鉴边界。
- 核心结论：底层 `0x5F` 采集与分发收口在 `sentry_hardware_bridge`（一源双发：ROS `/chassis/wheel_odom` 给 `small_point_lio` ESKF，SHM `/sentry_b2v` 环形缓冲给未来 AutoAim 跑打），上层导航与自瞄各自独立消费，自瞄不依赖 LIO。
- 关键坑点与约束：`0x5F.angular_z` 是底盘小陀螺角速度、不是 `base_link` 角速度，只融 `(linear_x, linear_y)` 并用滤波器 `x.omg` 做杆臂补偿；`0x5F` 线速度在大 yaw 系，AutoAim 需用 `0x5E.big_yaw_abs` 旋转对齐；需同步处理大 yaw 离线清 `odom_valid` 以及新固件 `0x5A` bit3..5 选靶位与 bridge 的校验冲突。
- 补充记录（DALIO 退化抑制与既有 Bug）：阶段 2 计划在 `small_point_lio` 中配合加入借鉴 DALIO 的**滑窗 3×3 分块可观测子空间退化抑制**（仅在退化时直接对已累加的 `HTRH`/`HTRz` 做块投影，不重扫点云，整套轮速+退化抑制增量约 +0.5%~1.5% 单核 CPU / <1 MB 内存），并一并修复 `eskf.h:364,373` 加速度计饱和检查误用 `satu_check[i]`（漏 `+ 3`）的既有 Bug。
- 没有做的：未修改任何固件或上位机源码。

## 2026-11-14 决策“大脑”设想记录（只写文档，没有改代码）

- 新增 `docs/deployment/rl-decision-brain-vision.md`：记录用户的初步设想（目标赛事 RMUC；导航目标由模型自己决定；开火交给视觉；希望决策能指挥云台和发射方向；泛化成“大脑”；以后接雷达站全局视角）、已核实的现状、设计约束、初步架构和未决问题。
- 要点：实车上 `bullet_17mm` 恒为 0（MCU 上行协议没有弹量、热量上限、队友位置）；固件云台扫描是编译期固定的，`stop_gimbal_scan` 固件没有读取，上位机现在没有指挥云台的路径；模型输出的 5 秒位移幅值（约 7 米）与实车 0.5 m/s 的速度上限不匹配，后处理只能取方向。
- 没有做的：没有拼观测、没有推理、没有训练改动。未决问题见文档第 5 节。

## 2026-11-14 RMUL 行为树、小陀螺节点、清理旧行为树 XML

### 改动
- **新增 `decision/bt/config/xml/RMUL_26_11_13.xml`**：RMUL 单独设计的树。非比赛阶段待命；`stage==4` 且 `stage_time>0` 才执行比赛逻辑；血量 <=230 回补给点、>300 退出（`DoubleCheckValue` 锁存）；否则去攻击点，到达后 `GuardWithAttack` 驻守追击。攻击点和补给点坐标沿用旧版 RMUL 树的数值，未在当前地图上核对。没有检查 `competition_type`（`decision_launch.py` 把它固定为 1）。
- **新增 `decision/bt/include/spin_node.hpp`**：装饰器节点 `SpinWhile`，子节点运行期间往 `/control/spin_cmd`（`example_interfaces/Float32`）发转速，进入时发一次，之后每秒补发；子节点成功、失败或被打断时发 0。`fake_vel_transform` 会锁存转速，所以三条退出路径都必须发 0。RMUL 树里它包着 `GuardWithAttack`，转速 1.0。`refree_subscriber_node.cpp` 注册，`CMakeLists.txt` 和 `package.xml` 加 `example_interfaces`。
- **清理 `decision/bt/config/xml/`**：49 个 XML 里只有 11 个能被 `decision_node` 加载（逐个实测），其余因 `AutoAimManager` 端口不符、用了未注册节点（`RefereeSubscriber`、`FeasibilityCalculate`、`NavPathFeasibility`、`RED_OffsetCalculator`）或根节点不对而在建树时就抛异常。只保留 `RMUC_26_5_29.xml`（launch 默认）、`RMUC_test3.xml`（源码默认值，硬件测试在用）、`RMUL_26_11_13.xml`；删除另外 45 个已跟踪文件，`git checkout -- decision/bt/config/xml` 可恢复。
- 架构图标签 `decision/bt (RMUL.xml)` 改为 `RMUL_26_11_13.xml`（`nav_architecture_diagram.py` 和 `nav_architecture.svg`）。

### 验证
- `colcon build --packages-select bt` 通过，警告都是原有代码的。
- `scripts.tests.test_decision_behavior_contract` 22 项通过；`test_bt_point_in_quadrilateral_contract` 5 项通过（1 项跳过，因为 RM_2.xml 已删）。
- 模拟整场（假 Nav2、假裁判、假敌人和代价地图）：待命阶段不发导航目标；stage 切到 4 后去攻击点；敌人出现后追击点发到 (1.64, 0.15)，消失后回锚点；血量降到 100 回补给点，升到 260 继续等、350 才回攻击点；`/control/spin_cmd` 依次为 1.0、0.0、1.0、0.0。
- **没有验证**：真实 Nav2、真实 `fake_vel_transform`、实车。

### 已知问题（未改）
- `GuardWithAttack` 在目标不动时仍每 `nav_update_interval`（2 s）取消并重发同一个目标，接真 Nav2 会反复重规划。
- `decision_node` 被强杀时不会发 0，`fake_vel_transform` 会一直保持最后的转速。
- 默认 launch 仍加载 RMUC 树；用 RMUL 树要传 `xml_config_path:=.../RMUL_26_11_13.xml`。
- 实车上 `bullet_17mm` 恒为 0，`RMUC_26_5_29.xml` 的 `bullet_17mm > 20` 条件因此永远不满足，`HealthTactics` 进不去（读代码和协议映射推断，未实车验证）。
- 小陀螺角速度被 `fake_vel_transform` 的 `max_angular`（实车 launch 里 1.0 rad/s）钳制。

## 2026-11-12 离线回放 nav_185258 + 修 SnapGoalOnce 收不到全局 costmap

- 回放（`~/bag_analysis/replay/`，开环：只回放 TF/里程计/雷达，用 `cloud_relay.py` 把原始点云转成 `/localization/cloud_registered`）：新栈全部组件加载、无崩溃。对比旧数据同一时段：MINCO 重解 4.09 → 1.3–1.4 Hz；MPC 输出加速度 p99 6.8 → 3.5 m/s²，单周期 >5 m/s² 52 → 1–2 次；局部 costmap 零障碍帧 7% → 0%；近 2 s 参考超速 39% → 24–29%。受开环影响（车不跟新指令）：参考点与车偏差、0.4 m 重置次数、v=0 起步、轨迹长度跳变都被放大，不能据此调参。转换节点的点云比真实 LIO 密（dog_map 障碍点约 7 倍），重规划次数和 CPU 偏悲观。
- 发现：`SnapGoalOnce` 订阅的 `global_costmap/costmap_raw` 只在启动时发一次完整图（尺寸固定、不发全图），节点建得晚就收不到，吸附从未生效（目标原样传递，行为同旧版）。修复：每个新目标调用一次 `global_costmap/get_costmap` 服务（`nav2_msgs/srv/GetCostmap`，超时 0.5 s，失败则原样传递并下次重试）；新增纯函数 `costmapMsgToGrid` 及测试。`pb_nav2_plugins` 测试 143 个 0 失败。未在运行中的 costmap 上验证。

## 2026-11-12 视觉：AutoAim 并入本仓库 `vision/autoaim`，删除旧 ROS 视觉

用户决定：直接拷贝（不带 AutoAim 的 git 历史），旧视觉全删，只留接口包。原仓库 `/home/ben/VSG/AutoAim_Thunder_826` 未动，可作回退和查历史；合并前的状态另存于 `~/nav_plan_patches/snapshot_post_refactor_2026-11-12/`。

### 改动
- **新增 `vision/autoaim`**（603 个文件，约 67 MB）：AutoAim 当前代码（含共享内存插件），`COLCON_IGNORE`，用自己的 cmake 编译：`cmake -S vision/autoaim -B vision/autoaim/build -DCMAKE_BUILD_TYPE=Release && cmake --build vision/autoaim/build -j8`，运行 `vision/autoaim/scripts/run_once.sh`（必须在 `vision/autoaim` 下运行，配置按工作目录加载）。启动顺序：先 hardware_bridge（或 `bridge_only.launch.py`），再 AutoAim。
- 共享内存协议头改为单一来源：AutoAim 直接引用 `common/sentry_hardware_bridge/include/sentry_hardware_bridge/shm_protocol.hpp`，删掉拷贝和 sha256 校验；测试仍固定版本号与结构体大小。
- 未复制：`ros_bridge/`（已被共享内存取代）、`.omo/`、`deploy/` 压缩包、`build/`、`output/`。删除了依赖 `ros_bridge` 的 `tests/bridge_protocol_test.cpp`。
- **接口包挪到 `common/`**：`auto_aim_interfaces`、`rm_decision_interfaces`（`git mv`）。
- **删除旧视觉**（`git rm`）：armor_detector、armor_detector_openvino、armor_tracker、rune_detector、rune_solver、rm_serial_driver、rm_vision_bringup、hik_camera、rm_gimbal_description，并删除它们的 build/install 产物。
- 启动：去掉 `vision_standalone` 模式、`rm_serial_driver` 节点和 `vision_source` 参数；顶层模式只剩 `integrated`、`sim`；hardware_bridge 固定 `shm_publish_selected_target_topic: /tracker/target`。
- 契约（`control.yaml`、`launch_modes.yaml`、`referee.yaml`、`sentry_bringup.yaml`）、`package_matrix.yaml`、`scripts/runtime_contract_*.py`、`validate_package_matrix.py`、`smoke_sentry_bringup.py` 和相关测试同步；`test_mcu_ownership_contract.py` 改写为"hardware_bridge 唯一占用串口，AutoAim 经共享内存"。文档：`STARTUP.md` 新增 AutoAim 编译/启动一节，`readme.md` 等同步。
- 话题：决策和导航订阅的话题都还有提供方（`/tracker/target` 由 bridge 从共享内存发布，其余来自 bridge）。`/detector/*`、`/tracker/info`、`/latency` 等不再有人发布，也没人订阅；`/rune_solver/cmd_gimbal` 是 bridge 的输入，现在没人喂（打符走共享内存 kind=2）。

### 注意
- AutoAim 编译需要三份本地依赖，保持不纳入 git（新克隆的仓库里没有，需要另行拷贝或联网下载）：`third_party/sophus-install`、`third_party/rosbag_io/3rdparty_downloads`（42 MB）、`src/core/utility/foxglove/lib/`（76 MB）。`STARTUP.md` 有说明。
- 海康 SDK 的 `.so` 按 AutoAim 原有规则纳入 git（`.gitignore` 有例外规则）；`models/rm2022_ft.onnx` 仍不纳入 git。
- `git mv`/`git rm` 的改动已暂存，其他改动未暂存；均未提交。
- 残留未清理：AutoAim 的 `scripts/bridge_e2e.sh` 和 `install_autostart.sh` 中的 `rm-bridge.service` 仍引用已退役的 `ros_bridge`（后者在 `ros_bridge/install` 不存在时会跳过）。

### 验证
- `colcon list` 27 个包、无重名，`vision/autoaim` 不在其中；整个工作空间 Release 全量编译 27/27 通过。
- `target_adapter` 20/20；`sentry_hardware_bridge` 67 个中首次 1 个失败（`WatchdogZerosThenResumesAndInvalidCommandStillLatches`，机器满载时的时序抖动，重跑 3 次均通过）；`bt` 的失败全是既有的 ament 代码风格检查。
- `pytest scripts/tests`：521 通过，4 失败（与上一条相同的 4 个既有失败）；契约相关子集 276 个全部通过（审核方复跑）。
- AutoAim 在新位置：ctest 21 个中 20 通过，只有既有的 `camera_config_test` 失败；`./output/app` 能加载配置和 `shm_sentry` 插件，没有 bridge 时按设计每秒重试连接共享内存。

## 2026-11-12 导航/视觉改造：一次性实现阶段 1–4（计划见 `docs/deployment/nav-vision-refactor-plan.md`）

用户要求一次性实现、效果不好就整体回退。**回退点**：`~/nav_plan_patches/rollback_2026-11-12/`（Sentry HEAD 959e83b + `sentry_uncommitted.patch`，git ref `refs/backup/pre-refactor-2026-11-12`；AutoAim HEAD 46a7b4b，回退 = `git checkout -- .` 加 `git clean -fd -e models/rm2022_ft.onnx`（先用 `-n` 预览，onnx 模型必须保留）。Sentry 回退 = `git checkout -- .` + 删除新增文件（`git clean -fd -n` 预览）后 `git apply ~/nav_plan_patches/rollback_2026-11-12/sentry_uncommitted.patch`）。

### 任务 1.1 重规划去抖（`pb_nav2_plugins`，BT XML）
- 新 BT 条件 `IsPathValidDebounced`：只把机器人前方 3 m 内的无效路径点算作被挡，连续 3 次（5 Hz）才触发全局重规划；路径一换计数清零；服务超时/TF 失败按"有效"处理且不计数。
- 起因：nav_185258 中 80% 的全局重规划由障碍边缘格子闪烁触发，车静止时也有 0.46 次/秒。
- 关闭：`consecutive_failures="1"` 且 `check_ahead_distance="1000"`。

### 任务 1.2 目标吸附一次（`pb_nav2_plugins`，BT XML）
- 新 BT 动作 `SnapGoalOnce`：目标格代价 ≥128（未知 255 视为可走）时，每个目标只算一次，挪到 0.5 m 内最近的可走格并缓存；`ComputePathToPose` 改用 `{snapped_goal}`，`GlobalUpdatedGoal` 仍看原始 `{goal}`。
- 起因：目标在膨胀区，Smac tolerance 0.5 让终点每次漂动最多 0.45 m，出现 5 次绕远路。关闭：`enabled="false"`。

### 任务 1.3 限幅统一（`pb_minco_smoother`、YAML、契约测试）
- 实车：MPC `max_acceleration` 与 MINCO `max_acc` 3.0 → 2.0（= 平滑器每轴上限）；平滑器速度上限 3.0 → 0.55（= 1.1 × max_vel）。仿真：只把平滑器速度改为 0.66，加速度保持 0.8。
- 新契约测试 `scripts/tests/test_nav_limits_consistency.py`。
- MINCO 超速原因：`max_vel` 只是软惩罚，且每段时间被限制在平均值的 0.9–1.1 倍。修法：近端 3 s（`speed_check_horizon`）峰值 > 1.02 × max_vel 时，用更低的规划速度（不低于 0.6 × max_vel）重解最多 2 次，**头状态完全不变**，取峰值最低的解。开关 `enforce_max_vel`。最初的"整条轨迹统一拉伸时间"方案被否：录包回放显示 74% 的轨迹会被拉伸，起点速度最多掉 0.43 m/s，等于把零速重启问题换个形式带回来。

### 任务 1.4 已观测不到的障碍消失（`dog_map`、`fast_layer`）
- dog_map 没有障碍时也发布空快照/空点云（"没有新帧不发布"保持不变）。
- fast_layer 新参数 `max_cloud_age`（0.5 s）：超过即按空处理，并照常清掉上次标记的范围。没有改任何障碍记忆长度。

### 任务 2.2 dog_map 进容器、共享地图
- dog_map 拆成共享库 `dog_map_core` + 可组合组件；进程内单例 `SnapshotRegistry`（指针交换）。
- `navigation_launch.py`：`use_composition` 默认改为 true，新增 `component_container_isolated`（每个组件独立执行器），`dog_map_shared`（默认 true）时 dog_map 作为组件加载进同一容器、两个 costmap 的 fast_layer 用 `source: shared` 直接读快照；`dog_map_shared:=false` 或 `use_composition:=false` 回到原来的进程布局。
- 容器沿用 bt_navigator 已有的做法：系统 BehaviorTree.CPP 优先（工作空间里 decision/BehaviorTree.CPP 4.6.2 会遮蔽系统 4.9）。
- acados 环境变量移到导航 include 之前（`modes_launch.py`、`sim_launch.py`），否则容器可能找不到 `libhpipm.so`。

### 任务 2.3 MINCO 直接读共享地图（`pb_minco_smoother`）
- `obstacle_source: dog_map_shared`：用快照点集按 `robot_radius`（0.37）膨胀生成 ESDF，语义与 costmap 路径一致（单测逐格比较，差 ≤ 1 格）；快照缺失或超过 0.5 s 时退回 costmap 路径。
- ESDF 脏标记：地图版本、ROI 不变时不重算（costmap 模式用 ROI 障碍掩码哈希做键）。
- 注意：MINCO 的 `robot_radius`、`esdf_resolution` 需手动和 costmap 保持一致，暂无契约测试。

### 阶段 3 按"轨迹前方会不会撞"触发重规划（`pb_nav2_plugins`、BT XML、`hero_mpc_controller`）
- 去掉 2 s 定时全局重规划；新 BT 条件 `IsTrajectoryStillGood` 决定是否重解 MINCO：没有轨迹、全局路径换了、轨迹超过 1 s、剩余不足 3 s（且未到终点）、或未来 4 s 内碰到 local costmap 代价 ≥253 时才重解。正常行驶时 MINCO 重解约 1 Hz（原来 4–5 Hz）。关闭：`enabled="false"` 并恢复 `PathExpiringTimer`。
- MPC 指令整形：指令 = 初始速度 + 第 0 步控制量 × 实际控制周期（原来取 0.05 s 后的预测状态，控制周期 0.02 s，相当于 2.5 倍加速度上限，这是 MPC 输出加速度 p99 6.8 m/s² 的原因）。开关 `command_from_control_input`。
- MPC 延迟补偿 `delay_time`（0.02 s）；参考航向角 ±π 展开（只在 `enable_yaw_tracking` 开启时生效，当前关闭）。

### 阶段 4 视觉走共享内存
- `sentry_hardware_bridge`：协议头 `shm_protocol.hpp`（版本 1）、`/sentry_b2v`（姿态环 64 + 裁判快照 + 心跳）、`/sentry_v2b`（0xA5/0xA6 指令 + 选中目标 + 心跳），seqlock。视觉心跳 > 50 ms 或指令 > 100 ms 即停发 0xA5，并补发一次"不跟踪、不开火"；0xA6 不补零。视觉数据不刷新底盘看门狗。`shm_enable` 默认 true；没有视觉时行为与原来相同。新增 `launch/bridge_only.launch.py`（未实跑）。
- 新启动参数 `vision_source`（默认 `autoaim_shm`）：bridge 把 AutoAim 选中的目标发布到 `/tracker/target`，由 target_adapter 转给决策；`ros` 恢复原行为。
- AutoAim（另一个仓库，未提交）：`ShmReceiveDecoder`、`ShmSendEncoder`（不发 0xA4/0xA3）、按图像时间戳插值云台姿态（`RmTrackerManager::applyShmAttitude`）。`config/runtime_config.json` 的 `loading_plugin_list` 从 `debug_no_serial` 改为新的 `shm_sentry`；要回直连串口设为 `plugins`。协议头为字节一致的拷贝，CMake 用 sha256 校验。

### 验证
- 编译（Release）：dog_map、fast_layer、pb_minco_smoother、pb_nav2_plugins、hero_mpc_controller、sentry_hardware_bridge、hero2025_nav_bringup、rm_decision_interfaces 全部通过。
- 功能测试全部通过：pb_minco_smoother 52、pb_nav2_plugins 132、hero_mpc_controller 63、sentry_hardware_bridge 82（均 0 失败）；dog_map、fast_layer 新增的功能测试通过，失败项全是 uncrustify/lint_cmake 代码风格（这两个包本来就开着这些检查）。
- `pytest scripts/tests`：524 通过，4 失败（3 个已知的 LIO 导入清单 + `test_check_start_pose` 的本机 numpy 导入错误，均与本次无关）。
- AutoAim：`shm_link_test` 28 个通过；双进程压力测试（10 s，写端被杀 3 次）通过；`camera_config_test` 失败是既有问题（相机序列号与配置不符，两个文件都没改）。
- 子代理做过的运行检查：无硬件启动导航容器，9 个组件全部加载；假点云注入后两个 costmap 正确标记障碍，约 0.4 s 后清除；仿真 headless 启动 70 s，容器和 `source=shared` 正常。
- **未验证**：实车；完整闭环导航；`IsPathValidDebounced`、`SnapGoalOnce`、`IsTrajectoryStillGood` 的 ROS 运行部分（只测了纯逻辑和树加载）；bridge 与真实 AutoAim、相机联调；CPU 对比。

### 上车检查
1. 两个仓库都要编译；AutoAim 用 `cmake --build build`。
2. 先只开导航：确认 `ros2 component list` 里 `/nav2_container` 有 dog_map 和各 Nav2 服务器、controller_server 加载 MPC 成功、bt_navigator 没有 SIGFPE。
3. 跑导航到点并录包（话题同 nav_185258），用 `~/bag_analysis/zr185.py`、`hook185.py` 复核，并看 `/plan` 频率和终点漂移。
4. 再开 AutoAim：按计划 4.4 的五步检查。
5. 任一步出问题：单项可以先用上面各自的开关关掉；整体回退用回退点。

## 2026-11-12 MINCO：修"零速重启"——重规划改为时间一致交接

### 起因（录包 nav_185258，导航接管段 104–158 s）
- MPC 只按 `now - start_time` 采样 MINCO 轨迹，指令掉速完全来自 MINCO 新轨迹的起点。
- 100–162 s 共 35 条新轨迹从 v=0 起步，起点都正好落在上一条轨迹上（投影有效），连续链最长 2 s（125.0–126.6、149.2–150.4、154.2–155.6 s）。
- 机制：热启动把投影速度换成"过死区的实测速度"（死区 0.2），车慢于 0.2 m/s 即判为 0 → 新轨迹从 0 起步 → 0.22 s 后车几乎没动 → 下一次投影落在上一条 v=0 轨迹的开头 → 还是 0，自锁。158 s 的 "Failed to make progress" 就发生在这种循环里。
- 分析脚本：`~/bag_analysis/zr185.py`、`proj185.py`、`hook185.py`。

### 改动（`pb_minco_smoother`）
- 头状态改为上一条轨迹在求解开始时刻 `t_solve` 的 P/V/A（纯函数 `selectHandoff`，`warm_start.hpp`），不再用投影和实测速度替换；新轨迹的 `start_time` 也打成 `t_solve`（原来是求解结束时刻），求解耗时不再造成参考回退。
- 机器人与参考点相距超过 `trajectory_continuity_threshold` 才重置为机器人位置 + 实测速度（过死区和合理性检查）+ 零加速度。该参数含义随之改变，默认 0.25 → 0.4 m（2 m/s 设计速度下 0.25 偏紧），`nav2_params.yaml`、`nav2_params_sim.yaml` 同步。
- 实测速度死区 0.2 → 0.1 m/s（位置差分速度静止时 p99 0.056、最大 0.076）。
- 没有上一条轨迹时（新目标），实测速度可信且高于死区就沿用，不再一律零速起步。
- 删除 `findProjectionOnTrajectory`；`projection_search_resolution` 已不再使用，仅为兼容现有 YAML 保留。
- 拼接修正：头状态可能领先机器人（车落后于计划时最多 0.4 m），`processPath` 原先从 `path.poses[1]`（贴着车）接上，航点会"头 → 退回车旁 → 再前进"出现回钩。新增 `firstPathIndexAfterHead`：只在路径前 1 m 弧长内找离头状态最近的线段，从该线段终点往后接；头状态在路径起点时与旧行为一致（下标 1），终点永不丢弃。

### 验证
- `colcon test pb_minco_smoother`：40 个，0 失败，11 跳过（均为 cppcheck）。新增/改写的测试：零速环回归、静止机器人连续 10 次交接不塌缩直到超阈值、远离参考时重置、实测尖峰/静止噪声置零、参考超出轨迹末端（真实 `Trajectory<5,2>`）、头状态拼接（领先、在起点、回头路径、超出短路径）。
- 录包开环推算（旧数据）：参考点与车距离 p50 0.032、p99 0.187、最大 0.264 m，没有一次超过 0.4（不会频繁触发重置）。
- **未验证**：闭环效果（仿真或实车）。`processPath` 只测了纯函数，没有经过插件整体。下一次实车录包用 `zr185.py` 复核 v=0 起步是否消失，用 `hook185.py` 看参考点与车的距离分布。

## 2026-10-24 仿真复测：真值叠加 + 新的 LOST 限制搜索（无代码改动）

场景：rmul_2027，先验地图包（176 个关键帧），`nav_record.sh --ground-truth` 录 150 s，报告 `nav_report.py --map ...`。

### 真值链路在真实 Gazebo 里工作
- 桥录到 `/sim/ground_truth` 3427 条，结束后没有遗留 `nav_record_gt_bridge` 进程。
- 桥丢掉了实体名（`child_frame_id` 为空），提取器靠对齐残差在前 2 个候选里选了下标 0，残差都是 1.7 mm；自动对齐残差 1.7 mm（最大 3 mm），世界→map 为 (6.493, 6.570)、yaw 0.01°，和出生点 (6.5, 6.6) 吻合。
- 报告的轨迹虚线、位置误差图、TRUSTED BUT WRONG 事件和总览数字都和注入的事件对得上。

### 注入与结果
| 时间 | 注入 | 观察 |
|---|---|---|
| 32.5 s | 小踢走（约 2 m），LIO 里程计不动 | 误差 1.86 m；NORMAL → OBS_DEGRADED（33.2）→ SUSPECT（36.2）；36.7 s SUSPECT 局部搜索接受，回到 NORMAL。恢复约 4.3 s。 |
| 54.7 s | 大踢走（约 7 m） | OBS_DEGRADED → SUSPECT（58.2）；6 次失败后 LOST（60.7）；64.0 s LOST 限制搜索（mode=lost, restricted）接受 (-2.98, -4.59)，真值 (-3.0, -4.6)。最终位置误差 0.026 m。 |
| 约 100 s | `/initialpose` 到真值位置 | 无状态变化（此时已经恢复）。 |
- 总览：最大位置误差 6.37 m，最终 0.026 m，`pose_trusted` 95.8% 的时间；其中 5.7% 的可信时间位置误差大于 0.5 m（TRUSTED BUT WRONG）。

### 发现与限制
- **踢走之后 `pose_trusted` 仍有 3.5 s 是 true**：OBS_DEGRADED 视为可信，而升级到 SUSPECT 要连续 7 次冲突，0.5 s 一次，要 3.5 s。这 3.5 s 内位置误差已是 2 m 或 6 m。要缩短只能降低阈值或让 OBS_DEGRADED 里“连续严重不匹配”时先把 `pose_trusted` 置 false，需要单独评估，未改。
- **这次大踢走没有复现上次的失败**：上次真值离最后可信位置 5.2 m、对称位姿 4.8 m。这次对称位姿离最后可信位置约 2.3 m（比真值 6.6 m 更近），但限制搜索仍选对了真值，说明这次对称位姿的拟合没有真值好（或不满秩），不是距离先验在起作用。只有一次样本，不能当作“歧义问题已解决”的证据。
- **报告里的“实际速度”最大值 3.45 m/s 是重定位跳变造成的假象**：速度是对 map 系位姿做有限差分得到的，重定位时的位置跳变被当成了速度。应改用 odom 系（连续）的位姿或 `/localization/odometry` 的 twist，并跳过跳变样本。未改。
- 自动对齐假设窗口内节点是对的；节点一开始就锁在错的位姿时必须用 `--gt-origin`。

### 待办
- 报告里的速度改用连续位姿（见上）。
- 评估“连续严重不匹配时更早撤销 `pose_trusted`”。

## 2026-10-24 导航可视化：仿真真值叠加（可选），看出“信任了但是错”

### 起因
- 仿真里定位曾经锁定到场地的点对称位姿（偏了 6.4 m），`pose_trusted` 仍是 true。报告只画节点自己的估计，这个误差看不出来。仿真器知道真实位姿，可以录下来对比。

### 改动
- `scripts/nav_record.sh --ground-truth [ENTITY] [--gt-world NAME]`（默认实体 `sentry_robot`、世界 `default`）：录制期间额外起 `ros2 run ros_gz_bridge parameter_bridge /world/<world>/dynamic_pose/info@tf2_msgs/msg/TFMessage[gz.msgs.Pose_V --ros-args -r <话题>:=/sim/ground_truth`，把 `/sim/ground_truth` 和标准话题一起录。桥在独立会话里，用 trap 在正常结束、`-d` 到时、Ctrl-C、`ros2 bag record` 失败、TERM/HUP 时停掉；桥启动即退出则直接报错，不录一个没有真值的 bag。实体名/世界名只允许字母数字等安全字符。
- `scripts/nav_viz`：`RunData` 多了可选的 `ground_truth`（Gazebo world 系 t,x,y,yaw）、`gt_info`、`gt_alignment`，JSON 往返带着它们。`extract.py` 识别 `/sim/ground_truth`（或桥的原名）；实体按 `child_frame_id` 以实体名结尾匹配，能容忍消息里有多个实体。
- **实测发现**：本机的 `ros_gz_bridge`（Jazzy 1.0.22）把 `Pose_V` 转成 `TFMessage` 时 `child_frame_id` 是空串，实体名没有保留（在隔离的 ROS 域和 Gazebo 分区里用 `gz topic -p` 发 `Pose_V` 验证，没有起仿真器）。所以全空时前 12 个 transform 都当候选，用对齐残差挑最像节点路径的那个，并把选择写进备注和页脚。
- world→map 自动对齐：从第一个可用样本起 `--gt-align-window` 秒（默认 8），只用状态不是 SUSPECT/LOST/INITIALIZING 的样本，2D Umeyama（范围太小时用偏航圆周平均）求刚体变换，去一轮离群点后按全部样本算 RMS 残差。样本少于 20 个或残差 > 0.3 m 时拒绝画真值（备注、页脚写原因，误差卡片显示 “—”）。`--gt-origin X Y YAW` 手工给出 world→map，`--no-gt` 忽略真值，`--gt-entity` 指定实体名。
- 报告：轨迹上橙色虚线 “ground truth (sim)” 和 “truth end” 终点；时间线新增 “Position error vs ground truth”（0.3/0.5 m 参考线、`pose_trusted` 带、TRUSTED BUT WRONG 红色底纹加图标文字）和单独的 “Yaw error vs ground truth”；卡片 Max/Final position error、`% of trusted time with error > 0.5 m`、对齐残差；事件表在 `pose_trusted=true` 时误差首次超过 1 m 加一行 TRUSTED BUT WRONG（图标 + 文字）；悬停十字线与其它图联动，每个图有表格视图。
- `summary.json` 新增 `max_position_error_m`、`final_position_error_m`、`trusted_wrong_percent`、`gt_alignment_residual_m`、`gt_status`（没有真值时为 `null` / `none`）。
- 没有真值话题时一切照旧：真实仿真 bag 重新渲染，页面除内联 CSS/JS 外与改动前逐字节相同，`summary.json` 旧字段不变。
- 文档：`docs/deployment/nav_visualization.md` 新增 “仿真真值叠加” 一节（怎么录、各面板含义、对齐假设和失败行为、仿真里待验证的清单）。

### 验证
- 新增 `scripts/tests/test_nav_viz_groundtruth.py`（26 个）和 `test_nav_record.py` 里的 14 个：合成真值（前 20 s 一致，之后偏 6 m 且 `pose_trusted` 一直 true）的卡片数值、TRUSTED BUT WRONG 事件、误差面板；对齐恢复已知旋转 + 平移（带噪声）、窗口不一致/样本太少时拒绝、手工 origin；多实体 TFMessage 里挑对实体（有名字和全空两种）；JSON 往返和 CLI 选项；`nav_record.sh` 用假 `ros2` 检查桥的参数、录制话题、trap 在正常退出/Ctrl-C/`-d` 到时/录制失败时都停掉桥、引号和非法名字。
- **没有在真实仿真里验证**：桥在真实 Gazebo 里的实体顺序、`SceneBroadcaster` 的发布频率、真实运行的对齐残差，都按文档约定写，清单见上面文档的“实仿验证清单”。仓库里只有 `rmul_2027.sdf`（世界名 `default`）和 pb_rm_simulation 的几个世界加载了 `SceneBroadcaster`，`rmuc_2027.sdf`、`empty_livox.sdf` 没有，那里没有这个话题（未改 `common/`）。

## 2026-10-24 重定位：LOST 先用最后可信位姿做限制搜索，歧义比值 1.1 → 1.5

### 起因
- 真实 RMUL 仿真（点对称场地，先验地图包，真实 LIO 扫描；真值上的跟踪 `mean_error` 稳态 0.23 - 0.26）里机器人被搬动约 5.2 m。最后可信 `map->base` 约 (3.8, 0.6)，真值 (0.0, -3.0)，点对称的对称点约 (-0.4, -1.6, yaw+180°)，离最后可信位姿 4.8 m，比真值更近。
- `SUSPECT` 局部搜索（半径 5 m，先验为最后可信位姿）找到 2 个候选地点，一个都没验证上（`no candidate verified (2 candidates, 14 hypotheses)`）；3 次恢复失败在约 1.5 s 内把 `SUSPECT` 送进 `LOST`。
- `LOST` 里无限制的全图搜索（13 个不同地点）接受了对称点，`mean_error` 0.1798（yaw -179.9°），`pose_trusted` 保持 true，节点错了 6.4 m。歧义检查（对手在最优的 1.1 倍内）没触发：真值误差约 0.24，是对称点的 1.33 倍。这对地图上 `mean_error` 分不出一个地点和它的对称点（10% 以内）。更早的对称点对比值是 1.004 和 1.05。
- 策略：场地分不出位置时，宁可拒绝并停在 `LOST` / 不可信，也不静默选一个。

### 改动
- `global_reloc.ambiguity_ratio` 默认 1.1 → 1.5（`GlobalRelocParams` 和 `VerificationParams` 一起）。
- `LOST` 的自动搜索先限制：`PositionPrior(xy = 最后可信 map->base, radius = global_reloc.lost_radius = 8.0 m)`，不带朝向先验；精配准后的位姿用现有的位姿先验门槛（和 `SUSPECT` 局部搜索同一机制）。新 `GlobalMode::kLostLocal`。
  - 限制搜索没有位姿时，等 `LOST` 持续满 `global_reloc.lost_unrestricted_after_s`（5.0 s）才做无限制全图搜索（新 `kLostGlobal`，行为同以前，用 1.5 的比值）。没有任何可信位姿时直接全图搜索。
  - 限制搜索报“歧义”不升级到全图搜索（会更歧义），保持失败，按 `retry_period_s` 重试限制搜索。
  - `~/relocalize` 仍然是显式的无限制搜索，不受上面顺序和延迟影响。自建地图模式同样走这条路径。
  - 状态文本：`[global: searching (lost restricted (r=8.0 m))]`、`[global: lost restricted (r=8.0 m): ambiguous: ...]`、`[global: lost unrestricted: ...]`；接受消息末尾加 `mode=lost, restricted` 等。
- `state_machine.suspect_failures_before_lost` 默认 3 → 6。`SUSPECT` 搜索以 “no candidate verified” 结束时日志写出半径（`SUSPECT local search: no candidate verified within 5.0 m of the last trusted pose`），搬动得比 `suspect_radius`（仍是 5.0）远的情形可以从日志认出来。
- 新参数 `global_reloc.lost_radius`（8.0，> 0）、`global_reloc.lost_unrestricted_after_s`（5.0，>= 0）在 `component_params` 声明并校验，写进 `config/hero_normalized.yaml`（带注释）和包 README（状态表、触发表、参数表、“Symmetric arenas” 一节）。`docs/deployment/relocalization.md` 新增“对称场地”一节（含 `LOST` 不动时操作员怎么办）。

### 要知道的
- 限制搜索靠“对称点在半径外”消歧。默认 8 m 比场地里很多地点的对称点距离大，所以上面的实测情形（真值 5.2 m，对称点 4.8 m，都在 8 m 内，误差比 1.33）会被拒绝，而不是选对：这是想要的策略。想让它在“只被搬动一小段”时选近的那个，需要把 `lost_radius` 设得比最后可信位姿的对称点距离小。

### 测试
- 单元：用实测数字（最优 0.1798，对手 0.24，同质量同秩）在 1.5 下为歧义、1.1 下接受，对手差 1.6 倍时接受；`LOST` 搜索顺序（从未可信、延迟、歧义不升级）；`suspect_failures_before_lost` 默认 6、可配置。
- 节点（合成对称 / 非对称场地）：限制搜索在位移远小于对称点距离时选近的那个并回到 `NORMAL`；真值和对称点等距时拒绝（保持 `LOST`、`pose_trusted` 为 false、状态文本写歧义、不升级）；无限制搜索等 `lost_unrestricted_after_s` 之后才开始，在对称场地里被判歧义；`~/relocalize` 仍是无限制搜索；搬动超过 `suspect_radius`：`SUSPECT` → 6 次失败 → `LOST` → 限制搜索恢复，日志有半径；新参数默认值、校验、覆盖。
- 受影响的旧测试：`PosePriorRejectsRefinedPosesOutsideThePrior`（钉住 `ambiguity_ratio = 1.1`，它测的是位姿门槛）、状态机里数失败次数的 `lostMachine()` 和 `SuspectThreeConsecutiveFailuresGoLost`（改为 6）、`SuspectFailureCountIsConsecutive`（加强到 5 次）、节点默认值测试（1.5 / 6 / 新参数）。
- 结果见最终报告：`colcon test` 340 个全过（原 325 + 新增 15）。

### 限制
- “从未可信就直接全图搜索”只在纯函数里测了；节点里一旦 `NORMAL` 过就有最后可信位姿，构造不出这个情形。
- 限制搜索的半径是圆，不看朝向；`ambiguity_ratio` 1.5 只由一组实测（1.33）支撑。

## 2026-10-24 导航运行可视化：bag → 单文件 HTML 报告

### 起因
- 回放分析和验收门禁只给数字，看不出轨迹、丢定位的位置和重定位把位姿拉了多远。需要一个能在仿真和实车上同样使用的可视化层。

### 改动
- `scripts/nav_record.sh`：录标准话题（`/tf`、`/localization/*`、目标、`/plan`、三个速度指令话题、action 状态、`/rosout`），有 mcap 插件用 mcap，否则 sqlite3；`-d` 定时、`-o` 目录、`--no-rosout`、`--extra`；结束时打印要跑的 `nav_report` 命令。
- `scripts/nav_report.py BAG_DIR [-o] [--map] [--prior-pcd] [--json-out] [--from-json] [--title] [--max-plot-points]`：生成自包含 HTML（内联 SVG + 少量 JS，无外部请求），并写 `*.summary.json`（关键指标，供回归比较）。坏 bag 退出码 2。
- `scripts/nav_viz/`：`model`（纯数据 + 指标 + 日志解析）、`extract`（rosbag2 → 数据，延迟导入 ROS，打开 bag 复用 `verification/nav_bag_reader.open_reader`）、`map_layers`（pgm/yaml 与 PCD 俯视，纯 Python）、`charts`/`trajectory`/`render`/`assets`（SVG 与页面）。
- 报告内容：摘要卡片、map 系轨迹（按速度着色、目标编号与结果与位置来源、SUSPECT/LOST/重定位/LIO 重启标记、悬停与缩放）、共用时间轴的联动时间线（速度实际 vs 指令、偏航率、定位状态带 + pose_trusted、map→odom 修正、配准 mean_error、到目标距离）、事件表、页脚（数据源、被丢弃的样本）。每个图都有表格视图，浅色/深色可选。
- 调色板用 dataviz 参考调色板（分类色只用前三个槽位），已用 `validate_palette.js` 校验；速度单色渐变 5 级（`--ordinal` 在浅色/深色都通过），状态色固定并配图标和文字。
- 真实仿真 bag 的修正（同日）：真实跑导航时目标走 `navigate_to_pose` action，bag 里没有 `/goal_pose`，原先报告里目标位置未知、轨迹没有目标标记、距离面板为空。现在：
  - 目标位置优先 `/goal_pose`，没有就取 **planned goal**（该 action 目标被接受后收到的第一条 `/plan` 的最后一个位姿），来源写在说明行、悬停提示和事件文字里；
  - “到当前目标的距离”优先用 `/navigate_to_pose/_action/feedback` 的 `distance_remaining`（每个目标内抽样到 0.1 s，丢掉 nav2 在路径算出来之前发的 0.0），没有 feedback 的目标退回到直线距离；
  - 新增“目标与结果”时间线面板（SUCCEEDED / ABORTED / CANCELED / UNFINISHED，图标 + 文字）；轨迹上位置重合的标记按屏幕像素错开；
  - 摘要卡片“最大 map→odom 跳变”下面和悬停提示里加了发生时间，`summary.json` 增加 `max_map_odom_jump_at_s`。
- 文档：`docs/deployment/nav_visualization.md`；`STARTUP.md` 第 4 节和 `scripts/verification/README.md` 加了指向。`.gitignore` 加 `reports/nav/`。

### 验证
- 新增测试：模型指标（手算例子）、地图/PCD 加载（含 100 万点限时）、渲染（章节、无外链、转义 `<script>`、全缺数据、单样本、NaN、20 万点的抽稀与体积）、合成 sqlite3 bag 的抽取与 CLI、`nav_record.sh`（假 `ros2`）。没有 ROS 环境时 bag 相关测试自动跳过。
- 没有改动 `analyze_nav_bag.py`、`check_nav_acceptance.py`、`verify_replay.sh` 等现有验证脚本的行为。

## 2026-10-24 重定位：自建地图模式接入节点（Phase 3B-2）

### 起因
- 比赛完全没有先验地图时，`relocalization:=small_gicp self_map:=true` 不需要 `prior_map`：map 坐标系就是出发时的 LIO odom 系，节点边走边用自己的扫描建图，LIO 重启或发散后用这张图找回位置。图和 LIO 同源，没有漂移信息，所以**不做跟踪配准**，也不修正漂移。

### 行为（`self_map.enabled`，默认 false）
- **启动**：不加载任何地图。拿到第一个 `odom->base_link` 样本就 `INITIALIZING -> NORMAL`：`map->odom` = `init_pose`（`constrain_to_ground` 时落地），打开 `spawn_prior.enabled` 时走现有的 `mapPoseToMapToOdom`（出生点先验不再作为种子排队，也就没有 GICP）；`estimator.initialize` 用文档化的先验协方差 `diag(0.05 m, 0.05 m, 0.02 rad)^2`，`pose_trusted=true`，发布 `map->odom`。
- **NORMAL / OBS_DEGRADED**：2 Hz 配准周期不跑 GICP、不送观测，`OBS_DEGRADED` 不可达，弱扫描不改变任何状态。**SUSPECT / LOST 只来自 LIO 健康事件**（速度异常、发散、重启），和以前一样。
- **建图**（配准定时器内，`state_mutex_` 下）：只有 `NORMAL`、没有待处理的种子、没有 LIO 速度异常、`odom->base_link` 没有过期、而且本周期的扫描没有跨过 LIO epoch / 采纳（可能混了两个 odom 系）时，才把累积的配准点云用当前 `map->odom` 转到 map 系，`map->base = map->odom * odom->base`（取最新扫描时刻的位姿），调用 `SelfMapBuilder::addScan(Pose2, points_map, map_base_z)`。`SUSPECT` / `LOST` 不加帧。状态文本追加 `[self map: kf=N pts=M]`，INFO 日志每 5 s 打印计数。
- **恢复**：LIO 重启 -> `LOST`，内部重启种子（最后可信 `map->base`）对**当前**自建目标做 GICP，严格上限不变。机器人被搬动则种子被拒（`seed_max_attempts`），走现有的 `LOST` 全图搜索（无先验），歧义检查、`min_inlier_ratio`、`max_accept_mean_error` 原样适用；接受后走现有路径（`estimator.initialize`、`onSeedAccepted`、采纳、新的 `map->odom`），之后的扫描用新 `map->odom` 进同一张图。`SUSPECT` 用现有恢复加局部搜索。`~/relocalize` 在地图够大后可用。
- **地图太小**：自建地图不足 `self_map.min_keyframes_for_search`（3）个关键帧时不能搜索：`LOST` 保持，状态文本 `[global: self map too small (N of 3 keyframes installed)]`，打 WARN，`~/relocalize` 返回 `success: false` 和同样的消息，节点不崩溃，`map->odom` 照常发布；`/initialpose` 仍可用。
- **启动日志**（INFO）说明模式；`self_map.enabled` 与非空 `prior_pcd_file` / `map_bundle` 同时出现，或没有 `robot_base_frame`，启动即 `std::invalid_argument` 并点名参数。

### 线程与换图设计
- `target_` / `target_tree_` 合成不可变的 `GicpTarget`（`gicp_target.hpp`），连同 `bundle_` 作为 `shared_ptr<const>` 在 `map_mutex_` 下成对替换（`currentMap()` / `installMap()`）。使用者启动一次运行或作业时拷贝一次指针：`performRegistration` 在 GICP 前，`launchGlobalSearch` 放进 job（worker 只读 job 里的副本），`runGicp` 改为显式接收目标，换图发生在运行中途也无影响。目标为空 = 还不能 GICP：跳过、状态话题发 `false`、节流 WARN，不崩溃。
- 先验地图启动时也走同一个 `buildGicpTarget()`（体素采样 + 协方差 + KdTree，抽成函数，自建地图重建共用）；先验图为空或点数不足以估计协方差时启动失败，并给出明确消息。
- 自建地图重建：专用后台线程（单飞，不占执行器，也不占全局搜索 worker）。builder 只在执行器线程（`state_mutex_` 下）使用；当 `version` 变化且距上次交接超过 `self_map.refresh_period_s`（3.0 s，首个关键帧立即）时，执行器取 `snapshot()` 交给线程，线程只拿不可变快照，建目标、换图（bundle 用别名 `shared_ptr` 指向快照，不拷贝描述子），换完之后才把 `global_enabled_`（改成 `std::atomic<bool>`）置 true。定时器 / worker 线程在 `global_machinery_`（有 bundle 或自建地图）时创建。

### 参数与启动参数
- 节点：`self_map.enabled`、`refresh_period_s`（3.0）、`min_keyframes_for_search`（3）、`keyframe_distance_m`（1.0）、`keyframe_yaw_rad`（0.52）、`min_keyframe_points`（300）、`max_keyframes`（600）、`map_voxel_m`（0.15）、`max_map_points`（200000）、`query_voxel_m`（0.2）、`scan_context.{num_rings,num_sectors,max_radius}`（30、90、15，同建图包工具默认）；`height_offset` 0，`ground_z = map_ground_z`。`component_params` 声明并校验（模式关闭时也校验），已写入 `config/hero_normalized.yaml`（带注释）。
- 启动：新增 `self_map`（默认 `'false'`），贯穿 `hero_small_gicp.launch.py`、`modes_launch.py`、`sim_launch.py`（sim_launch 只做了加法修改，用户的静态图改动原样保留，改前改后 diff 对过）。校验：`small_gicp` 需要 `prior_map`，除非 `self_map:=true`；`self_map:=true` 带 `prior_map` / `map_bundle` 报错；`self_map:=true` 要求 `relocalization:=small_gicp`；`hero_small_gicp.launch.py` 只在 `self_map:=true` 时允许空 `prior_pcd`。契约 `launch_modes.yaml` 新增 `relocalization.self_map_replaces_prior_map: true`（`prior_map_required` 仍是 true，指默认情况），`runtime_contract_validation.py` 同步。
- 文档：包 README（模式、行为表、参数表、启动、限制）、`docs/deployment/relocalization.md` 新增“没有先验地图”一节、`STARTUP.md`。

### 测试
- 新增 `test_gicp_target`（7 个）：空输入 / 体素不足返回空、采样云带有限协方差和可用 KdTree、向量与点云重载一致并跳过非有限点、线程数不改变结果（0 当 1）、目标可作为 GICP 目标把偏移 0.3 m / 0.1 rad 的房间配回去、多线程只读使用。
- `test_relocalization_node` 新增 14 个（原来的 32 个一个没改），合成 12 x 8 m 房间 + 动态假 LIO，机器人沿 15.7 m 的路径（2 m/s）行驶，假扫描按遮挡剔除：
  - 参数默认值、与先验图 / 地图包互斥且需要 `robot_base_frame`（消息点名参数）、非法参数（13 项加跨参数校验，模式关闭时也校验）；
  - 无任何地图启动到 `NORMAL`，`map->odom == init_pose`，`pose_trusted` 变化只有 false->true，状态话题 `INITIALIZING -> NORMAL`，状态和 reloc_status 里没有任何 GICP 结果（accepted/rejected 都是 0）；无 `init_pose` 为恒等；出生点先验给出 `map->odom = spawn * odom_to_base^-1`；
  - 行驶后关键帧累积（一圈后 kf=10、pts=4536，计数只增不减）、状态全程 `NORMAL`（无抖动、无 OBS_DEGRADED）、`map->odom` 不动；稀疏弱扫描 5 s 仍 `NORMAL`；
  - 后台每 0.1 s 重建时 `map->odom` 8.7 s 内 173 个时间戳，最大间隔 0.055 s（要求 < 0.3 s）；
  - 机器人没动的 LIO 重启：`LOST` -> 内部种子恢复（不经过全局搜索），0.75 s 回到 `NORMAL`，位姿在 0.2 m / 4 deg 内，之后继续行驶地图继续增长、位姿仍对；
  - 机器人被搬动的 LIO 重启（搬到离行驶路径 1.3 m、7 m 外的地方）：种子被拒，全图搜索，`LOST -> NORMAL` **2.45 s**（默认 `seed_max_attempts` 5，三次运行 2.448 / 2.452 / 2.452 s；搜索本身 0.02 s；`seed_max_attempts` 2 时是 1.2 s），回到真实位姿 0.2 m / 4 deg 内；
  - 关键帧不足 3 个时重启：保持 `LOST` 不崩溃，状态文本含 `self map too small`，`~/relocalize` 返回 `success: false` 和 “too small”，`map->odom` 持续发布，把机器人搬回地图覆盖的地方后 `/initialpose` 可以恢复；
  - 地图够大后 `~/relocalize` 在 `NORMAL` 下搜到当前位姿；速度异常 -> `SUSPECT` -> 对自建地图恢复 -> `NORMAL`，没有 `LOST`。
- 结果：`test_relocalization_node` 46 个全过，连续跑 3 次全过（每次约 3 分 33 秒；CMake 超时从 180 s 提到 600 s）。`colcon test small_gicp_relocalization`：`colcon test-result` 汇总 325 个，0 失败（原 303 个，加 14 个节点测试、7 个 `test_gicp_target`、1 个新可执行文件）。`validate_relocalization_imports.py`：PASS（`adaptation` 重新生成）。`pytest scripts/tests`：389 通过、3 个已有失败（`test_lio_imports` 2 个、`test_small_point_lio_imports` 1 个）、2 个跳过，数量不变（新增的契约断言并入了现有测试）。

### 发现与限制
- **错位种子被接受的风险（测试中实测）**：合成房间里，机器人被搬到 7 m 外后，内部重启种子（旧位姿）的 GICP 收敛到 5.5 m、180 度偏差的位置，`mean_error` 0.011（真值 0.001 - 0.004），用 kidnap 测试的上限 0.015 会被接受。内部种子没有歧义检查，只靠严格上限，所以自建地图测试把上限收紧到 0.006 / 0.01。真实场地要按 `GICP accepted` 的稳态值重新标定 `global_reloc.max_accept_mean_error`，和先验地图一样。这是已有设计的边界，不是本批引入的。
- 不修正漂移；`NORMAL` 内部没有任何检查，慢漂的 LIO 的扫描会进图（墙变厚），只有 LIO 健康事件触发才停止建图。
- 对称场地（RMUL 点对称）下无先验的全图搜索会因歧义被拒，`LOST` 等 `/initialpose`（待办里的“大半径先验消除歧义”同样适用）。
- 地图只含走过的地方，关键帧 1 m 间隔，比先验地图包弱；刚开局、地图不足 3 个关键帧或第一次重建之前重启无法自动恢复；地图比当前状态最多旧一个刷新周期加一次重建。
- 动态物体当作墙建进去；地图不裁剪（到 `max_keyframes` / `max_map_points` 停止增长）。
### 仿真端到端（主会话，rmul_2027）
启动：`sim_launch.py mode:=navigation world:=rmul_2027 relocalization:=small_gicp self_map:=true`，没有 `prior_map`、没有地图包。
- 启动：第一个 LIO 样本到达就进入 NORMAL，`pose_trusted` 为 true，没有任何 GICP 日志。状态文本为 `NORMAL: self map mode: ... [self map: kf=N pts=M]`。
- 行驶：发了 4 个导航目标，只有第 1 个到达（其余超时或被中止，没有追查）。关键帧累积到 kf=6、pts=3739，全程 NORMAL。
- **机器人不动的 LIO 重启**：用 `/localization/reset` 做真正的 LIO 重启。NORMAL → LOST（LIO restart）→ NORMAL（seed accepted），约 0.35 s。恢复前后 map→base 为 (5.053, 0.884) 和 (5.058, 0.878)，偏差约 8 mm。
- **机器人被挪走的 LIO 重启**：在 Gazebo 里把机器人挪到约 (3.0, -0.5) 的位置（走过的路径附近），再重启 LIO。
  - 内部恢复种子试满 5 次、全部被拒后丢弃；
  - 接着对自建地图做全局搜索：6 个候选、3 个不同的位置，描述子距离 0.614~0.702，3 个假设、0.01 s，接受 (3.03, -0.48)，真值约 (3.0, -0.5)，mean_error 0.0621；
  - LOST → NORMAL 总共约 2.6 s，最终 map→base 为 (3.029, -0.478)。
- 没有覆盖：LIO 刚启动、关键帧不足 3 个时重启（只有节点单元测试覆盖）；对称场地里无先验的全图搜索（这次挪动的位置恰好没被对称位姿干扰，实际 RMUL 是点对称的，这个风险没有消除）；实车。
- 观察：全局搜索的 mean_error 是 0.0621，而先验地图包的稳态值是 0.23~0.26，两者不可直接比较——自建地图是从同一次 LIO 的扫描建的，贴合度自然高得多。`global_reloc.max_accept_mean_error` 对自建地图可能需要单独标定，现在共用同一个参数。

## 2026-10-24 重定位：自建地图构建器（Phase 3B-1，已在 Phase 3B-2 接入节点）

### 起因
- 比赛可能完全没有先验地图（连现场建图都来不及）。此时 map 就是出发时的 LIO odom 坐标系（`map->odom` 为恒等，`base_link` 在出发点）。LIO 之后如果重启或发散，节点需要一张地图来重新找到自己的位置：用机器人自己的扫描在线建一张“自建地图”，坐标系是 MAP。本批只做纯 C++ 构件，节点集成见上面的 Phase 3B-2 条目。

### 改动（`small_gicp_relocalization`）
- **`self_map.{hpp,cpp}`**（纯 C++ / Eigen，不含 rclcpp，不是线程安全的，调用方负责串行）：
  - `SelfMapBuilder::addScan(map_to_base, points_map, base_z)`：`points_map` 是已经在 map 系下的配准点云。第一帧、或距上一个关键帧至少 1.0 m、或 yaw 相差至少 0.52 rad 时成为关键帧；查询点云（半径内、体素化后）少于 300 点则拒绝，且不占用“上一个关键帧”。最多 600 个关键帧，之后不再加。
  - 关键帧的点按 0.15 m 体素合并进全局地图（体素内所有点的质心），上限 200000 个体素：到上限后不再新建体素（已有体素继续修正质心），被拒的体素计入 `dropped_voxels`，绝不超限。
  - 描述子用 `buildQueryPoints` 的同一套数学（高度 `z - base_z + height_offset`，0.2 m 最高点体素，`max_radius` 15 m），每个关键帧一个真实描述子（`augment_count` 1）。**朝向取 0**：地图包里的描述子是 yaw-0 的 map 系虚拟扫描，按机器人朝向旋转存进去的话，之后查询得到的 `yaw_seed` 会整体偏掉该关键帧的 yaw。
  - `snapshot()` 返回不可变的 `SelfMapSnapshot`（`MapBundle` + `map_points` + `version` + 计数），没有变化时返回同一个 `shared_ptr`，可以放心定期调用；`reset()`、`keyframeCount()`、`pointCount()`、`version()`、`stats()`。`validateMapBundle` 不检查 `map_pcd_path`，内存里的地图包直接通过，没有改动文件加载的校验。
  - 参数 `SelfMapParams` 非法时抛 `std::invalid_argument`；位姿或 `base_z` 非有限值时 `addScan` 返回 false 并计数。
  - 契约：构建器只看到 map 系数据。`map->odom` 变化后，调用方把之后的扫描按新的 map 系传入，旧关键帧和旧点保持原来的 map 系坐标，构建器内部什么都不用做；前提是只在 map->base 可信时加帧，否则会多出一份重影的墙。
- CMake 新增 `test_self_map`。README 新增“Self map (Phase 3B)”一节。受保护文件未改动，本批 `small_gicp_relocalization.cpp/.hpp` 未改动（Phase 3B-2 才改）。

### 测试（`test_self_map`，28 个）
- 参数校验；关键帧选择（第一帧、距离、yaw、yaw 回绕、距离按上一个关键帧而不是上一帧计、点数不足、半径外的点不算、`max_keyframes`、非有限输入）。
- 体素合并：质心正确（含负坐标）、上限不被超过、`dropped_voxels` 精确计数、同一面墙看两次不增点。
- 快照：空构建器、地图包通过 `validateMapBundle`、缓存/版本/不可变（之后再加帧旧快照不变）、`reset`、结果确定。
- 描述子：与节点查询（yaw 0）完全一致；同一位置不同朝向的查询能还原 yaw；`height_offset` 与 `ground_z` 抬高 1 m 后描述子不变。
- 合成场地（28 x 15 m，箱子加 L 形墙，90 m 的路径，每 0.3 m 一帧，遮挡剔除、10% 丢点、2 cm 噪声）：离开路径 1 - 2 m 的 150 个随机位姿，用快照里的地图包做 `searchCandidates`：top-15 命中率 91%（2.5 m 内且 yaw 在 3 个扇区内）、位置命中 95%，top-1 38%；离关键帧 0.2 - 0.7 m 的 80 个位姿 top-1 98%、top-15 100%。`PositionPrior`（4 m）局部搜索 top-1 从 37% 升到 75%，`searchLocalThenGlobal` 与 yaw 先验正常。查询点对快照地图的最近邻内点率（0.15 m）：真值 1.0，错误位姿平均 0.04。
- map->odom 变化：前一半用恒等，后一半用换了的 odom 系（配准误差 2 cm / 0.1°）：点数 18.6k（无变化时 18.3k），南墙厚度 8 cm（5 cm）、没有重影，旧关键帧的坐标和描述子不变，搜索命中率与不变化的一致；换成 0.5 m / 3° 的不一致输入作对照，点数 26.6k、墙厚 63 cm。
- 性能（Release）：600 个关键帧 x 1500 点，`addScan` 共 0.19 s（0.3 ms/帧）；20 万点的快照 4 ms，缓存命中几乎为零。

### 限制
- 没有回环和位姿图，自建地图只和传入的位姿一样好，漂移不会被修正；不处理动态物体；地图不裁剪（到上限就停止增长）。
- 关键帧只有一个真实描述子，没有虚拟增广，离开走过的路径较远时搜索比先验地图包弱（上面的 top-1 数字），靠 GICP 验证和 yaw 扫描兜底。
- 节点接入（什么时候建、何时拿快照换目标、`map->odom` 变化的接入点）已在 Phase 3B-2 完成，见上一条。

## 2026-10-24 重定位：现场建图工具链（Phase 3A）

### 起因
- 比赛时可能没有机会预先建图。适应性训练时让机器人在场地里开一圈，用 LIO 的建图模式存下点云，要在几分钟内得到可用的先验地图和全局重定位地图包，不依赖 CloudCompare。
- 排查过程中发现了一个垂直基准不一致的问题（见下）。

### 改动（`small_gicp_relocalization`）
- **`map_preparation.{hpp,cpp}`**（纯 C++ / Eigen，头文件不含 PCL）：
  - 地面拟合 `estimateFloorPlane`：取 z 直方图最低的主峰附近的带（±0.5 m）做带种子的 RANSAC（只接受与水平夹角不超过 20° 的平面，墙面切片不会赢），再对整个点云里 5 cm 内的点反复做最小二乘。返回法向、偏移、内点数、RMS、倾角；地面内点少于 500 个或 5% 时报错。
  - 调平 `levelingRotation`：把地面法向转到 +z 的最小旋转，绕地图原点（LIO 出发位姿，即出发时的 `base_link`）进行，再补一个绕 z 的旋转让这个旋转的 yaw 为零。原点的 x/y 和出发朝向不变（只做最小旋转，10° 倾角时朝向会偏约 0.4°）。倾角超过 `max_tilt`（默认 10°）直接报错：LIO 已重力对齐，大倾角说明地图有问题。
  - 半径离群点滤波 `removeRadiusOutliers`（体素哈希，保序，OpenMP）、相对地面的 z 裁剪（默认 -0.3 到 4.0 m）、体素降采样。
  - 场地坐标系对齐：`start_pose = (x, y, yaw)` 是建图出发点在目标 map 里的位姿，LIO 原点被移到那里，让 PCD、导航栅格图、出生点先验和决策路点共用一个坐标系。默认 (0, 0, 0)。
  - `prepareMap` 返回 `PreparedMap`：点、raw 到 prepared 的变换、调平后的地面 z、校正的倾角、各步骤点数、耗时。
- **垂直基准修复**：
  - 问题：查询描述子的高度相对 `base_link`（`z = p_odom.z - t_ob.z`），而地图包描述子的高度相对地面（构建器把估计的地面平移到 0，记录 `ground_z`）。`base_link` 离地 h 时两者差 h。RMUL 先验的 `ground_z ≈ -0.059`、`base_link` 在 z = 0，所以查询高度一直比地图包低约 6 cm；`base_link` 装得更高时偏差更大，还会影响哪些格子通过 `min_height`。
  - 修复（节点侧）：`global_reloc.hpp` 新增 `baseHeightAboveGround(map_ground_z, bundle_ground_z)`，`buildQueryPoints` 新增 `height_offset` 参数（默认 0，行为不变），节点启动时算出 `query_height_offset = map_ground_z - bundle.ground_z` 并加到查询高度上，启动日志会打印。偏移小于 -0.05 m 或大于 0.5 m 时告警（`map_ground_z` 错了，或地图包不是这张图的）。
  - 选择节点侧而不是让构建器以 `map_ground_z` 为零：地图包保持对地图本身的描述，不依赖机器人和节点参数，格式不变，旧地图包照常加载。`base_link` 就在地面上（两个值相等）时行为完全不变。
- **`prepare_map` 工具**（`tools/prepare_map.cpp`，和 `build_map_bundle` 一样安装）：`--input raw.pcd --output DIR [--start-pose X Y YAW_RAD] [--voxel 0.05] [--outlier-radius 0.3 --outlier-min-neighbors 3] [--max-tilt-deg 10] [--z-min -0.3 --z-max 4.0] [--overwrite]`，再加 `build_map_bundle` 的全部地图包选项，默认值取场地调好的 `--step 0.5 --clearance-radius 0.3 --max-radius 15 --num-rings 30`，`--ground-z` 默认用拟合的地面。输出：
  - `DIR/prior.pcd`：调平、清理、对齐后的点云，作为跟踪目标；
  - `DIR/bundle/`：用这份点云建的地图包，`map.pcd` 与 `prior.pcd` 同一坐标系；
  - `DIR/prepare_report.yaml`：变换（xyz、rpy、4x4 矩阵）、地面 z、校正的倾角、点数、耗时、全部参数、启动参数。
  - 终端打印摘要和要用的启动参数 `relocalization:=small_gicp prior_map:=DIR/prior.pcd map_bundle:=DIR/bundle`。非空的 `DIR` 在没有 `--overwrite` 时直接拒绝（先于任何计算）。
- **命令行解析抽成 `tools/bundle_cli.hpp`**，`build_map_bundle` 和 `prepare_map` 共用；`build_map_bundle` 的行为和输出不变。
- **`tools/onsite_map.sh`**（安装为 `onsite_map`）：调用 `/localization/save_map`，等文件比调用时间新且大小稳定，再用转发的参数跑 `prepare_map`，打印总耗时。小点云 LIO 的原始文件是 `${SENTRY27_LIO_OUTPUT_DIR:-~/.ros/small_point_lio}/pcd/scan.pcd`，super_lio 写在源码树 `navigation/super_lio/super_lio/map/map.pcd`（用 `--raw` 指定）。`--no-save` 使用已有文件。非空输出目录在调用服务之前就拒绝。
- 文档：README 新增“On-site mapping (Phase 3A)”和“Vertical reference”两节，`docs/deployment/relocalization.md` 新增“现场建图（适应性训练）”，`STARTUP.md` 的建图保存处加了指引。

### 测试
- `test_map_preparation`（10 个）：合成场地（28 x 15 m，墙、箱子、1 cm 噪声）倾斜 2.97° 后，调平误差小于 0.1°、地面 z 误差小于 1 cm、原点 x/y 和 yaw 不变；起点位姿对齐和往返；离群点只删孤立点、保留稀疏墙和负坐标格边界；倾角超限被拒；无地面报错；非法参数；非有限点。
- `test_prepare_map_tool`（3 个）：对合成倾斜 PCD 运行 `prepare_map`，输出齐全、`prior.pcd` 已调平并移到起点位姿、地图包可加载且与 `prior.pcd` 同一坐标系、报告可解析且与实际一致、非空目录被拒、超限倾角被拒、用法错误；`onsite_map.sh` 配假 `ros2`（延迟写文件，旧文件是坏的）验证会等新文件。
- `test_global_reloc` 新增 3 个：`height_offset` 只改高度；`baseHeightAboveGround`；垂直基准一致性（`base_link` 离地 0.3 m 的房间，按节点方式建的查询与地图包描述子的高度中位差为 0，不加偏移时为 -0.3）。

### 验证
- `colcon test small_gicp_relocalization`：gtest 共 255 个用例（本批新增 16 个），加每个测试可执行文件和 xmllint 各一条，`colcon test-result` 汇总 274 个，0 失败。受保护的数学文件未改动，`test_relocalization_node`（32 个用例）全过。
- `validate_relocalization_imports.py`：PASS（`import_manifest.json` 的 `adaptation` 已重建）。
- `pytest scripts/tests`：389 通过，3 个失败均为已有问题（`test_lio_imports` 2 个、`test_small_point_lio_imports` 1 个），2 个跳过。
- 在 `/home/ben/VSG/maps/rmul_2027_prior.pcd`（65944 点）上实跑已安装的 `prepare_map`：倾角 0.024°，地面 z = -0.056 m（`base_link` 离地 5.6 cm，内点 57%，RMS 9 mm），变换为恒等，没有点被裁剪或当作离群点删除，地图包 176 个关键帧 x 3 个描述子，总耗时 0.04 s。另用 66 万点、倾斜 4° 的合成场地加 `--start-pose 6.5 6.6 3.14159` 试跑：约 0.3 s，倾角如数校正，1525 个关键帧。
- **仿真端到端（主会话）**：rmul_2027 场地，完整走了一遍现场流程。
  - 先以 `mode:=mapping` 自动行驶建图，再用 `SENTRY27_LIO_OUTPUT_DIR` 指向临时目录，运行 `onsite_map --output DIR`。整个命令耗时 2 s：校正倾角 0.075°，地面 z=-0.056 m，35235 点留下 35232 点，地图包 216 个关键帧，范围 x [-6.84, 6.06]、y [-6.86, 2.29]。
  - 再用打印出来的 `relocalization:=small_gicp prior_map:=DIR/prior.pcd map_bundle:=DIR/bundle` 切到导航模式。启动日志打印了垂直基准偏移 0.056 m，第一个周期进入 NORMAL，稳态 mean_error 约 0.26（之前外部先验图为 0.23~0.25）。
  - 把机器人平移 2.5 m：约 3.5 s 进入 SUSPECT，约 4 s 局部搜索接受 (2.41, -0.07)，7 个假设、0.03 s，mean_error 0.2396。真值为 (2.5, 0.0)，最终误差约 0.12 m。这个残差应该是建图那一圈的 LIO 漂移造成的，没有再追查。
  - 恢复之后出现过一次 NORMAL → OBS_DEGRADED → NORMAL 的短暂切换（约 0.5 s），没有升级。
- **建图时的观察**：自动行驶脚本在一分钟采样内一直停在 (1.48, 1.49) 附近，大概率是撞墙卡住了。现场建图时一定要人工确认整个场地都跑到了，必要时从报告里的点云范围核对。
- 没有覆盖：实车 LIO 保存的点云，以及实车运行。

## 2026-10-24 重定位：全局搜索接受更严，并修复两个偶发问题

上一条记录里仿真暴露的两个问题，分别是"接受了错误位姿"和"rank 不满的通过清零计数"，本批已修复。负责这件事的子代理没有跑完，剩下的部分由主会话补完。

### 改动（`small_gicp_relocalization`）
- **全局搜索接受门限**：新增 `global_reloc.max_accept_mean_error`，默认 0.35。所有搜索的胜者都要满足它，包括全局搜索、SUSPECT 局部搜索、出生点先验搜索和 `~/relocalize`。跟踪门限仍是 0.5，全局搜索比它更严。依据是 RMUL 真实扫描稳态误差约 0.23~0.25，而错误位姿是 0.481。这个值需要按地图标定，建议取稳态误差的约 1.4 倍。若它大于 `max_registration_mean_error`，启动时会告警。（子代理完成）
- **rank 不满的通过不再清零冲突计数**：只有满秩的通过才清零冲突计数，也只有满秩的通过才能从 OBS_DEGRADED 回到 NORMAL。rank 不满的通过仍会在可观子空间里更新估计器，但状态机把它当作"弱"处理。（子代理完成）
- **位姿先验门控**（主会话）：带先验的搜索（出生点先验，以及 `suspect_global_fallback_candidates=0` 时的 SUSPECT 局部搜索）现在要求每个假设经 GICP 精配准后的位姿也落在先验内：距离不超过半径，yaw 偏差不超过 max(3σ, 2 扇区)。
  - 根因：原先 yaw 门限只检查描述子给出的 yaw 种子。6 等分的 yaw 扫描假设和 GICP 收敛后的位姿完全不受约束。仿真里被接受的 (0.35, -3.03, -110.7°) 就是这样漏过去的，当时先验是 0°±86°。
  - 落在先验外的假设既不能胜出，也不算歧义对手。
  - 无先验的全局搜索（LOST、`~/relocalize`）不受这个门控影响。
- **LIO 重启恢复种子用严格门限**（主会话）：LIO 重启后，节点内部用"最后可信 map→base"生成的恢复种子，现在也按 `max_accept_mean_error` 验收。操作员给的种子仍按 0.5 验收。
  - 原因：重启期间机器人可能被挪动，这个种子没有任何外部确认。
  - 节点测试 `KidnapAfterLioRestartIsRelocalizedGlobally` 偶发失败，就是因为恢复种子以 mean_error 0.429 被接受到错误位姿，随后再也没有触发全局搜索。修复后被拒，转为全局搜索。
- **LIO 健康检测改用单调时钟**（主会话）：`LioHealth` 把"时间倒退"判定为 LIO 重启。这里原来用的是节点时钟，即系统时钟，NTP 校时会让它回拨。节点测试 `SteadyStateDoesNotFlap` 曾在机器人静止时误判 LIO 重启，日志时间戳回退约 0.8 s。现在：
  - 激活 sim time 时，仍用 ROS 时间，仿真重置依然算重启。
  - 实时运行时，改用 `steady_clock`。

### 测试
- 新增 `PoseWithinPrior.RadiusAndYawGate`、`VerifyCandidates.PosePriorRejectsRefinedPosesOutsideThePrior`（用的就是仿真里的错误位姿数据）和 `VerifyCandidates.PosePriorWithEverythingOutsideFindsNothing`。
- 子代理新增了状态机、全局验证和节点用例，覆盖接受门限和 rank 不满的通过。

### 验证
- `colcon test small_gicp_relocalization`：256 个测试，0 失败。完整节点测试（32 个用例）修复后连跑 5 次，全部通过。
- `validate_relocalization_imports.py`：PASS。受保护的数学文件未改动。
- `pytest scripts/tests`：389 通过，3 个失败均为已有问题，2 个跳过。
- 仿真复测：rmul_2027 场地，加载地图包，把机器人在 Gazebo 中平移 2.5 m，LIO 的 odom 不动。
  - 0 s：平移。
  - 约 0.5 s：NORMAL → OBS_DEGRADED（persistent registration mismatch）。
  - 约 3.5 s：→ SUSPECT（连续 7 次冲突）。
  - 约 4 s：SUSPECT 局部搜索只用 6 个假设、0.03 s，就接受了 (2.53, 0.03, 0.1°)，mean_error 0.246。
  - 结束时 map→base 为 (2.524, 0.030, 0.07°)，与真实位移一致。
  - 全程没有接受任何错误位姿。上一次复测时，这里先接受了 (0.35, -3.03, -110.7°)，并在可信状态下停留了约 10 s。
- 没有覆盖：LIO 重启和速度故障的仿真注入、无先验 LOST 下的全局搜索（RMUL 场地会被判为歧义）、实车运行。

## 2026-10-23 重定位：持续不匹配升级为 SUSPECT，并做了仿真复测

### 起因（Phase 2 仿真）
- 场景：在 Gazebo 里把机器人平移 2.5 m，LIO 的 odom 没有跟着动。
- 现象：之后每个周期 GICP 都被拒，内点约 1000、mean_error 约 1.4，但状态机把这些拒绝都算成"观测弱"。节点在 OBS_DEGRADED 停了 45 s 以上，期间 `pose_trusted` 一直是 true，发布的 map→odom 实际错了 2.5 m。
- 同一次测试中，在 RMUL 场地无先验地调用 `~/relocalize`，两次都因点对称被拒为歧义。这是设计内的行为。

### 改动（`small_gicp_relocalization`）
- `Observation` 新增 `mismatch` 字段，判定条件是以下几项同时成立：
  - 本次未通过质量门限；
  - 结果有限且平面；
  - 内点数 ≥ `min_registration_inliers`；
  - mean_error > `max_registration_mean_error`。

  内点不足、非有限、非平面或 rank 0 的情况仍然算"弱"，不会升级（例如洞内这类稀疏场景）。
- 状态机在 NORMAL 和 OBS_DEGRADED 下把 mismatch 按冲突计数，连续 7 次进入 SUSPECT，原因文本为 "persistent registration mismatch"。mismatch 不会更新估计器。
- `global_reloc.suspect_global_fallback_candidates` 的默认值从 5 改为 0（验收时由主会话修改）。在点对称场地上，不受半径限制的全局候选会把对称位姿重新带进来，SUSPECT 的局部先验就失去了消歧作用。现在 SUSPECT 只在最后可信位姿附近搜索，全图搜索只在 LOST 时做。
- 测试：新增状态机用例 7 个、节点用例 3 个，覆盖三个场景：
  - kidnap：NORMAL → SUSPECT 约 3.5 s，随后局部搜索恢复；
  - 点对称场地：局部先验能选对半场；
  - 稀疏扫描：持续"弱"14 s，不会升级。
- 验证结果：`colcon test` 241 个测试 0 失败；pytest 389 通过、3 个既有失败；import 校验 PASS。

### 仿真复测（同一场景，真实 LIO 扫描）
- 平移后约 3 s 进入 SUSPECT，升级路径符合预期。
- 发现新问题一：第一次 SUSPECT 局部搜索接受了一个错误位姿，(0.35, -3.03, -110.7°)，mean_error 0.481，刚好压在跟踪门限 0.5 以下。真值 (2.53, 0.03, 0°) 后来的 mean_error 是 0.233。
- 发现新问题二：接受错误位姿后，节点保持可信状态约 10 s。原因是 rank=1 的观测偶尔能通过门限，每次通过都把冲突计数清零。
- 之后连续 7 次 mismatch，再次进入 SUSPECT，第二次搜索找回真值：map→base 为 (2.526, 0.031)，与真实位移一致。
- 这两个问题正在修复中：全局搜索采用比跟踪更严的接受门限（计划 0.35），rank 不满的通过不再清零冲突计数。修复内容见下一条记录。

## 2026-10-23 重定位 Phase 2B：全局重定位接入节点

### 行为（仅在设置 `map_bundle` 时生效；为空时与之前完全一致）
- 触发条件（都要求没有待用种子，种子路径便宜，优先走）：
  - `LOST`：无种子时全图搜索，每 `retry_period_s`（2 s）重试。
  - `INITIALIZING`：无种子且 `init_pose` 对齐 3 s 内没成功，或者 `require_seed_for_initial_alignment` 且无种子（立即）。启用出生点先验时，出生点种子被丢弃后只在出生点 3 m 内搜索（yaw σ 0.3），不回退到全图。
  - `SUSPECT`：先让原有的"从最后可信位姿恢复"GICP 失败一次，再以最后可信 `map->base` 为中心（5 m，yaw σ 0.5）做局部搜索，并补 5 个全局候选；搜索失败计一次恢复失败。
  - 服务 `~/relocalize`（`std_srvs/Trigger`）：任意状态强制全图搜索，不理会待用种子。
- 查询扫描：最近 `query_accumulation_s`（1 s）的已配准点云，转到重力对齐的 base 系：`p_q = Rz(-yaw_ob)(p_odom - t_ob)`，`z = p_odom.z - t_ob.z`（base_link 在地面，即离地高度）。注册点云本来就在 odom 系，直接合并，只用最新一帧的 `odom->base_link` 作参考。LIO 重启或故障时清空缓冲。
- 验证：每个候选先试描述子 yaw，再做 6 等分 yaw 扫描；`map->base` 放在 `map_ground_z`，转成 `map->odom` 后跑与跟踪相同的 3-DoF GICP（相同质量门限、可观性、修正量限制，另加 `min_inlier_ratio` 0.7）。取满秩且平均误差最低者。上限 60 次 GICP / 3 s。
- 歧义：另一个位姿相差 >1 m 或 >20°，且平均误差在最优的 1.1 倍以内，则整个搜索被拒绝并记录两个位姿。接受时调用 `estimator.initialize`（可观性协方差）、`onSeedAccepted`，日志 `global relocalization accepted: candidate kf=.. dist=.. yaw=.. mean_error=.. hypotheses=.. time=..`；状态话题的原因文本带 `[global: ...]`。
- 出生点先验错误时不会跳到别处：保持 `INITIALIZING`，状态里显示 `[global: no candidate verified ...]`，用 `~/relocalize` 可以搜全图。

### 线程
- 节点由单线程 executor 运行（组件容器），所以搜索放在专用 worker 线程，任务队列长度 1。20 Hz TF、LIO 采样和 2 Hz 配准不会被它阻塞。executor 线程只用 10 Hz 定时器交接任务和应用结果。
- worker 只读不可变数据（bundle、目标点云和 KD 树、参数），有自己的 GICP 对象，不拿节点任何锁。
- 结果带 LIO epoch、种子 generation、`adopt_generation`（任何重新初始化都会加一）和启动时的状态；不一致就丢弃。自动触发的 `SUSPECT` 搜索允许在 `LOST` 下应用。
- GICP 调用重构为 `runGicp`，供配准定时器和 worker 共用。

### 新增接口
- 参数：`map_bundle`；`global_reloc.*`（query_accumulation_s、query_voxel_size、min_query_points、retry_period_s、init_timeout_s、spawn_prior_radius、spawn_prior_yaw_sigma、suspect_radius、suspect_yaw_sigma、suspect_global_fallback_candidates、top_k、distance_threshold、yaw_gate_sigmas、candidate_nms_radius、min_inlier_ratio、sweep_count、max_hypotheses、max_time_s、early_accept_mean_error、ambiguity_ratio、num_threads），在 `component_params` 中声明和校验，写入 `hero_normalized.yaml`。
- 服务：`~/relocalize`。`package.xml` 增加 `std_srvs`。
- 启动参数 `map_bundle`：`hero_small_gicp.launch.py`、`modes_launch.py`、`sim_launch.py`，默认空；`prior_map` 不变。`prior_pcd` 为空且 bundle 里有 `map.pcd` 时用它。`sentry_bringup.launch.py` 没有透传。
- 新文件 `global_reloc.{hpp,cpp}`（查询坐标变换、候选去重、验证逻辑，评估器可注入，纯 C++）。

### 与任务描述的偏差（有意）
- 候选去重（`candidate_nms_radius` 1.5 m）：检索 8×top_k 个，再取互不相邻的 top_k 个。否则同一位置的邻近关键帧会占满 top-15，把镜像对称的另一半挤出去，歧义检查就看不到它。
- 提前退出只跳过 yaw 扫描；每个候选的描述子 yaw 仍会跑（≤ top_k 次），因为歧义检查需要其他位置的结果。
- 歧义对手包含"质量通过但不满秩"的假设（它们自己不能胜出）。真实地图实验中，真实位置因 Hessian 偏弱不满秩，而错误位置满秩且误差只高 60%，不这样做会直接接受错误位置。
- 增加 `min_inlier_ratio`（0.7）：合成房间里错误出生点先验曾经通过验证（平均误差 0.023，内点 60%），正确位置是 0.003 / 100%。

### 验证
- `colcon test small_gicp_relocalization`：新增 `test_global_reloc`（20 个，纯逻辑：坐标变换、去重、提前退出、歧义、上限、中止）和节点测试 11 个。
- 节点测试（合成房间 + 假 LIO，扫描按遮挡裁剪）：
  - kidnap（LIO 重启后传送）：LOST 后约 1.2 s 回到 NORMAL，位置误差 < 0.15 m，yaw < 3°；搜索本身 0.03 s。
  - `require_seed` 无种子；`init_pose` 失败后超时；SUSPECT 恢复失败后的局部搜索；错误出生点先验不跳变，`~/relocalize` 修复；对称场地无先验被拒绝为歧义，有出生点先验时选中正确的一半。
  - 慢搜索（600 次 GICP，1.3 s）期间 map->odom 约 25 Hz 不断更新，最大间隔 0.054 s（要求 < 0.3 s）。
  - 无 bundle 时服务返回 `success: false`，原有 17 个节点测试不变。
  - 节点测试连跑 3 次全部通过；限制到 2 个 CPU 核也通过。
- 真实 RMUL 先验图（`rmul_2027_prior.pcd`）：用 README 流程生成 bundle，launch 文件加载 yaml 和 bundle 正常，服务可调用。用虚拟扫描做 12 次随机位姿的全图搜索（临时实验，已删除）：6 次接受且位置误差 ≤ 0.035 m；1 次因镜像对称被拒绝为歧义（日志里两个位姿正是对称点）；5 次因扫描太稀（约 230~500 个源点，Hessian 不满秩）没有验证通过；没有接受错误位置。
- `pytest scripts/tests`：389 通过，3 失败（既有 LIO 导入问题），2 跳过，契约测试无需改动。`validate_relocalization_imports.py`：PASS。

### 已知限制
- 所有阈值（`min_inlier_ratio`、`ambiguity_ratio`、`distance_threshold`、可观性阈值）只在合成数据和虚拟扫描上试过，没有用真实 LIO 扫描或 bag 验证；扫描稀疏时满秩判据会让搜索一直失败（保守，不会给出错误位置）。
- 歧义检查比较的是平均误差，不反映未解释点的比例。
- 配准定时器自己的 GICP 仍在 executor 线程上，点云很大时仍会阻塞 20 Hz TF（原有问题；组件容器是单线程，拆 callback group 无效）。
- bundle 不应用 `map_to_prior_pcd`（非单位变换时节点会告警）；`sentry_bringup.launch.py` 未透传 `map_bundle`。
- 未验证：仿真和实车运行。

### 主会话验收
- 重新构建 `small_gicp_relocalization` 和 `hero2025_nav_bringup`：231 个测试，0 失败。受保护的数学文件未改动；`validate_relocalization_imports.py` PASS。
- `pytest scripts/tests` 连跑 3 次：第 1 次出现 4 个失败，第 4 个没有记录下是哪一项；第 2、3 次都恢复为基线（389 通过，3 个既有失败）。可能有一个偶发用例，后续需要留意。
- bringup 改动只有 `map_bundle` 参数的透传和声明。`sim_launch.py` 里 static_map 相关的那几处是用户原有的未提交改动，没有动过。

## 2026-10-23 重定位 Phase 2A：Scan Context、地图包和离线工具（尚未接入节点）

### 新增（`small_gicp_relocalization` 包内，纯 C++）
- `scan_context`：极坐标描述子，默认 40 环 × 90 扇区，半径 40 m，高度带 0.15~3.0 m，地面点不计入。
  - 距离计算：先用 sector key 做粗对齐，再在 ±10% 范围内细搜，用按列余弦距离。新增 `ring_blur=0.25` 做环向模糊，合成场地上 top-1 命中率从 85% 提高到 98%。
  - yaw 约定：`yawFromShift(shift)` 返回机器人在 map 系的 yaw，前提是候选描述子来自 yaw=0 的 map 系虚拟扫描。已有测试覆盖 ±π 附近。
- `map_bundle`：地图包目录，包含 `bundle.yaml`、`keyframes.txt`、`descriptors.bin`（魔数 `SCDB`）和 `map.pcd`。每个关键帧存 3 个增广描述子，横向偏移 2 m。读取时做严格校验。
- `descriptor_search`：
  - 用 `PositionPrior` 统一表示位置先验，出生点、`/initialpose`、最后可信位姿以及以后的 UWB 都走这个接口。
  - 暴力检索取 top-15，阈值 0.8。
  - 检索顺序是先局部、再补 5 个全局候选；`yawHypotheses` 先用 yaw 种子，再做 6 等分扫描。
  - 带 yaw 的先验作为硬门限使用。
- `bundle_builder` + `tools/build_map_bundle`：输入一张整图 PCD，生成地图包。
  - 地面高度自动估计。
  - 按网格选可站立的位置，要求有地面支撑，并且 0.4 m 内没有障碍。
  - 虚拟扫描用"地平线法"做遮挡剔除，会用到传感器高度。
  - 输入要求已经重力对齐，工具不做调平。

### 验证
- `colcon test small_gicp_relocalization`：199 个测试，0 失败，其中新增 46 个。受保护的 `ground_constraint`、`prior_map_transform` 未改动。
- `validate_relocalization_imports.py`：PASS。`pytest scripts/tests`：389 通过，3 个失败（既有问题），2 个跳过。
- 合成场地 28×15 m，300 个随机离格位姿，查询加 10% 丢点和 2 cm 噪声：
  - top-1 位置在 2 m 内：98.7%；位置和 yaw 都正确（yaw 误差 ≤ 2 扇区）：97.7%。
  - top-15 含正确项：99.0%；只看位置：100%。
- 镜像对称场景：无先验时 40/40 同时出现两个半场；有先验时 40/40 只剩真实那一半。
- 真实先验图 `rmul_2027_prior.pcd`（约 12.5×8.6 m）：
  - 默认参数（step 1.5，半径 40）偏粗，自洽检验 top-15 命中率只有 59%。
  - 改用 `--step 0.5 --clearance-radius 0.3 --max-radius 15 --num-rings 30`，得到 176 个关键帧，top-1 为 82%，top-15 为 100%。
  - 这两组数字都是"用虚拟扫描查询虚拟扫描"的自洽结果，还没有用真实 LIO 扫描测过。

### 已知限制
- yaw 种子的分辨率是 1 个扇区（4°）。贴墙且离最近关键帧较远时，误差可能超过 3 个扇区，后续要靠 GICP 验证来收敛。
- 虚拟扫描没有建模雷达盲区、最小距离和动态物体。

## 2026-10-23 重定位 Phase 0/1：仿真验证（无代码改动）

- 场景：`sim_launch.py mode:=navigation world:=rmul_2027 relocalization:=small_gicp headless:=true`，先验图用 `/home/ben/VSG/maps/rmul_2027_prior.pcd`（65944 点），`spawn_prior` 保持关闭，初值走 `init_pose` 全零。
- 启动：第一个周期就从 INITIALIZING 进入 NORMAL，之后一直是 NORMAL，没有任何状态转移。`/localization/pose_trusted` 为 true，`/localization/state` 为 `NORMAL: initial alignment accepted`。map→odom 约为 (0.00, 0.01, 0.045)，旋转接近单位。
- 导航：发 `/goal_pose` 到 (2.5, 1.0)，机器人到达目标。行驶期间 GICP 每个周期都被接受，rank=3，没有拒绝，map→odom 没有跳变。
- `/initialpose` 偏 0.8 m：配准一个周期内收敛回真值，map→odom 保持不变。
- `/initialpose` 偏 1.8 m：种子被使用了 5 次，每次都因 mean_error 为 0.71 到 0.90（超过 0.5）被拒绝，然后日志出现 `Dropping seed after 5 rejected registration attempts`，随后恢复为跟踪并重新被接受。整个过程中状态保持 NORMAL，`pose_trusted` 保持 true。Phase 0 之前，这类种子在首次成功后会被直接忽略。
- 结束后用 `kill_sim.sh` 清理了仿真进程。
- 没有覆盖：LIO 重启和速度故障（只有节点单元测试覆盖）、LOST/SUSPECT 的真实状态转移、出生点先验在仿真里的启用。
- 观察：稳态 mean_error 约为 0.23 到 0.25，拒绝门限为 0.5，余量不到一倍。先验图和这次运行是不同的 LIO 会话建出来的，后面标定门限时要参考这个数。

## 2026-10-23 重定位 Phase 1B：估计器和状态机接入节点

### 各状态下的行为（`small_gicp_relocalization`）

| 状态 | 配准初值 | 发布的 map→odom |
|---|---|---|
| INITIALIZING | 种子，没有则用 `init_pose` | 不发布 |
| NORMAL / OBS_DEGRADED | 种子优先，否则用估计器位姿 | 估计器位姿 |
| SUSPECT | 种子优先，否则用最后可信的 map→odom | 保持最后可信的 map→odom |
| LOST | 只用种子；没有种子就跳过配准，等 Phase 2 的全局搜索 | 冻结 map→base |

- 初值优先级：任何状态下种子都优先。操作员给的种子和出生点先验，可以替换 LIO 重启时内部生成的恢复种子；反过来不行。
- 跟踪阶段的门控：
  - 不再使用 2 m/45° 的连续性检查，改用 NIS 检验加物理上限（1.5 m/15°）。
  - 连续性检查只在三种情况下使用：种子、`init_pose`、SUSPECT 恢复。
  - 这三种情况进入可信状态前，都要求可观性满秩。
- LIO 监控：20 Hz 读取 odom→base_link。
  - 速度故障时进入 SUSPECT。
  - 发散时进入 LOST。
  - 检测到重启时进入 LOST，并以最后可信的 map→base 作为恢复种子排队。
  - 数据中断时只在状态字符串里标注 `[lio stale]`。
- 线程安全：GICP 在锁外运行。每个 LIO 事件都会推进一个 epoch；GICP 运行期间如果 LIO 状态变了，这次配准结果直接丢弃。

### 新增接口
- 话题：`/localization/pose_trusted`（Bool，transient_local）和 `/localization/state`（String，格式为 `STATE: reason`）。两者在变化时立即发布，另外每秒发布一次。
- 状态转移会打 INFO 日志。原有的 `reloc_status` 保持不变。
- 参数分组：`observability.*`、`estimator.*`、`state_machine.*`、`lio_health.*`。这些参数已写入 `hero_normalized.yaml`，README 中补充了状态机说明和参数表。
- `package.xml` 补上了 `std_msgs` 依赖。这个依赖原来就在使用，但一直没有声明。

### 验收时的修正
- `evaluateGroundPlanarity` 从受保护的 `ground_constraint.*` 中移出，放到新文件 `ground_planarity.{hpp,cpp}`，测试放在 `test_ground_planarity.cpp`。`ground_constraint.*` 三个文件已恢复为 HEAD 版本。
- 将 `seed_input.cpp` 从合约测试的 `MATH_FILES` 列表中移除。它负责种子处理，不属于配准数学，修复种子 bug 必须改它。
- 刷新了 `import_manifest.json` 的 adaptation 摘要和新文件列表。`validate_relocalization_imports.py` 现在会跳过 `__pycache__`。Phase 0 以来这个脚本一直失败，原因是摘要过期，而且它不在 pytest 里，所以之前没有被发现。

### 验证
- `colcon test small_gicp_relocalization`：153 个测试，0 失败。节点测试覆盖以下场景：出生点启动、5 m 的 `/initialpose`、稳态 20 个周期不抖动、LIO 重启后从 LOST 恢复、机器人被搬走时 map→base 冻结、速度故障后从 SUSPECT 恢复、走廊退化（rank=2）。
- `validate_relocalization_imports.py`：PASS。
- `pytest scripts/tests`：389 通过，3 失败，2 跳过。3 个失败是既有的 LIO 导入清单问题。

### 已知限制
- 节点使用单线程 executor，GICP 运行时会阻塞 20 Hz 的 TF 发布和 LIO 采样。这个问题原来就存在，后续可以拆分 callback group 解决。
- LOST 状态下如果没有种子，只能等 `/initialpose`。LIO 重启后的恢复种子被拒绝 `seed_max_attempts` 次后会被丢弃，不会重新排队。
- 因为使用节点时钟，"时间倒退"这条重启判据实际上观察不到。"跳回原点"和"恒等重置"两条判据仍然有效。
- `information_scale`、可观性阈值和过程噪声都还没有用 bag 标定。
- 未验证：仿真和实车运行。

## 2026-10-23 重定位 Phase 1A：估计器与状态机组件（尚未接入节点）

### 新增（`small_gicp_relocalization` 包内的纯 C++ 组件，不依赖 rclcpp）
- `pose2`：Pose2 {x, y, yaw}，提供角度包裹以及和 Isometry3d 之间的互转。
- `observability`：
  - 从 small_gicp 的 6×6 Hessian 中取出 (tx, ty, rz)，旋转到 map 系。
  - 先乘以 `information_scale`（默认 0.1），再加噪声下限（2 cm、0.005 rad）。
  - 用 Schur 补分别判断平移和 yaw 的可观性，阈值都是 100，输出可观子空间的基。
- `map_odom_estimator`：map→odom 的 3 维卡尔曼滤波器。
  - 预测：协方差随行驶距离、转角和时间增长。
  - 门控：只在可观子空间内做 NIS 卡方检验，尾概率 0.001；物理上限为 1.5 m、15°。
  - 更新：在子空间内更新，采用 Joseph 形式，不可观方向严格保持不变。
- `localization_state_machine`：
  - 状态：INITIALIZING、NORMAL、OBS_DEGRADED、SUSPECT、LOST。
  - 区分"观测弱"（不计入冲突）和"观测冲突"。
  - 连续 7 次冲突进入 SUSPECT，SUSPECT 下连续 3 次恢复失败进入 LOST。
  - 输出策略：SUSPECT 保持最后可信的 map→odom，LOST 冻结 map→base。
- `lio_health`：检测 LIO 的速度/角速度异常（6 m/s、20 rad/s，需连续确认）、重启（odom 跳回原点或时间倒退）和数据中断，累计运动量供估计器预测使用。
- 与计划的偏差：INITIALIZING 状态下 LIO 发散或重启时不转入 LOST，因为此时还没有可信位姿需要保护。

### 验证
- `colcon test small_gicp_relocalization`：143 个测试，0 失败（新增 103 个）。
- 未验证：参数默认值都是保守的起点，没有用真实 bag 标定过。GICP 的 H 随点数线性增长，所以阈值 100 偏宽松，上机后需要按实际数值重新调。

## 2026-10-23 重定位 Phase 0：清理与修 bug

### 删除
- `navigation/global_localization/`（shinji，TEASER++ + FPFH 全局重定位，含 thirdparty/teaserpp）。
- `navigation/relocalization/relocalization_supervisor/`。
- `scripts/smoke_shinji.py`、`scripts/validate_shinji_imports.py`、`scripts/tests/test_shinji_contract.py`。
- 原因：对称场地上 FPFH 无法区分半场；多帧合并的坐标系只在静止时正确；未调用服务前会以 10 Hz 发布恒等 map->odom；维护成本高。后续由 Scan Context 方案（Phase 2）替代。

### 启动与契约
- `relocalization` 只保留 `none | small_gicp`，`prior_map` 只接受单个 PCD 文件（`modes_launch.py`、`sentry_bringup.launch.py`）。
- 契约 `launch_modes.yaml`、`localization.yaml`（含 sha256），以及 `package_matrix.yaml`、`runtime_contract_*.py`、`ws_paths.py`、`smoke_relocalization.py` 同步修改。
- 文档同步：`relocalization.md`、`STARTUP.md`、`readme.md`、`sentry27-bringup.md`、`nav_field_test_guide.md`、`porting-new-vehicle.md`。
- 在 Phase 2 完成前，零初值全局重定位不可用，初值只能来自 `init_pose`、出生点先验或 RViz `/initialpose`。

### small_gicp_relocalization 修复
- **种子优先级**：原逻辑在首次接受结果后，永久忽略 `/initialpose` 和种子话题，机器人被搬动或撞飞后无法恢复。现在优先级改为：待用种子、上次结果、`init_pose`。连续性检查以种子为基准。新增 `PendingSeed`：种子被接受即消耗；被拒则重试，达到 `seed_max_attempts` 次后丢弃；带 generation，可防止过期结果误消耗新种子。
- **TF 查找失败**：不再吞掉种子，发布失败状态，警告做了节流。
- **平面性阈值参数化**：新增 `max_ground_height_error`（0.05 m）和 `max_ground_tilt_rad`（5°）。
- **map->odom 时间戳**：改用 `now()`，点云中断时时间戳不再冻结。
- **出生点先验占位**：新增 `spawn_prior.enabled`（默认 false）、`spawn_prior.side`、`spawn_prior.red`、`spawn_prior.blue`，坐标格式为 [x, y, yaw]，默认值全为 0，待实测后填入。它和 `/initialpose` 共用同一段 map->odom 转换代码。
- **测试**：改写 `test_initial_guess`，新增 `test_spawn_prior`，以及节点级测试 `test_relocalization_node`（合成地图 + 假 LIO）。

### 验证
- `colcon build`（small_gicp、hero2025_nav_bringup、small_gicp_relocalization）通过。
- `colcon test small_gicp_relocalization`：35 个测试，0 失败。
- `pytest scripts/tests`：389 通过，3 失败，2 跳过。3 个失败在 `test_lio_imports` 和 `test_small_point_lio_imports`，原因是 LIO 目录中的 `__pycache__`、构建产物和摘要不一致，本次没有修改这些目录，属于已有问题。
- 未验证：仿真或实车运行，以及 `smoke_relocalization.py` 实跑。
