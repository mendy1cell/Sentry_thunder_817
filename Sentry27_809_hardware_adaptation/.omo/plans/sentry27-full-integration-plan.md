# Sentry_thunder_817 整机整合计划

> 状态：草稿 v1（2026-08-17，待评审）
> 目标：把 rm_vision_ws（自瞄视觉）与 Sentry27_809_hardware_adaptation（导航/决策/硬件桥）
> 从「两套各自闭环、零互通」整合为「单机一体、fail-closed、契约可验证」的完整上位机。
> 前置：阶段 0 已完成——两工作区重建干净、8 个旧路径文件修复、门禁脚本默认路径修复、
> monorepo（github.com/mendy1cell/Sentry_thunder_817，私有）已建立。

## 0. 现状与核心断链（调查结论）

| # | 断链 | 现状 | 影响 |
|---|---|---|---|
| 1 | 串口主权 | rm_serial_driver 与 sentry_hardware_bridge 操作同一物理串口、同一冻结协议；bridge 只有下行半条链（chassis_twist），解码出的裁判/云台数据不上 ROS 话题 | 同车只能跑一个；上行数据在新架构中空缺 |
| 2 | 命令命名 | Sentry27 输出 /control/chassis_cmd_vel + /control/spin_cmd；视觉侧订阅 /cmd_vel_chassis + /cmd_spin + /robot_control（526 参考命名），全工作区无发布者 | 底盘命令到不了视觉侧 |
| 3 | 裁判数据 | 三轨并行：rm_decision_interfaces（视觉发布，无人订阅）/ serial_interfaces::Refree（bt 需要，喂它的测试节点被注释）/ bridge 内部 canonical 字段（不上话题） | 决策层零裁判输入 |
| 4 | 目标数据 | 视觉发 /tracker/target（auto_aim_interfaces/Target，odom 系）；nav_cv_bridge 期待 /tracker/autoaim（interfaces/TrackerOutput，base_link 系）且从未被 launch | /global_targets→GuardWithAttack 整链死 |
| 5 | 决策层 | decision_launch 不被 modes_launch 引用；/tovision 无订阅者；/carrot_pose 双发布零订阅；refree_msg/radar_msg/trigger_msg 零发布者 | 行为树空转 |
| 6 | TF | 视觉 odom→gimbal_link vs LIO map→base_link（/map→odom→base_link）双 odom 语义 | 坐标不可互用 |
| 7 | 实车 | sentry27.yaml profile configured:false（缺固件版本/by-id/相机外参等硬件事实） | hardware_smoke 拒绝启动 |

已确认完成的前置：视觉 P0（0xA5=52B 含 dz2，static_assert 通过）；门禁基线
（232 单测 + 6 smoke 全绿，对仓库自身 install/）。

## 1. 设计原则（整合期间不可违反）

1. **单写者**：物理串口仅 sentry_hardware_bridge 一个 writer（合同要求，设备锁）。
2. **契约先行**：任何话题/节点图变更同步更新 config/contracts/*.yaml 与 smoke 门禁；门禁不过不得合并。
3. **fail-closed**：默认 disabled 模式零节点零动作；看门狗零帧；stale-zero 语义不因整合而弱化。
4. **协议冻结**：线上字节（9 种 MCU 包）、CRC、包长永不在整合中改动；动协议 = 另立 protocol v2 项目。
5. **每阶段独立可验证**：一个阶段一个门禁增量，可回滚到上一阶段绿态。

## 2. 阶段分解

### 阶段 A：串口主权收敛（核心裁决，先做）
目标：bridge 成为唯一 MCU 读写者；rm_serial_driver 退出物理串口。

- A1 bridge 下行补齐：订阅自动瞄准输出话题（0xA5 vision_target）、云台命令（0xA6 rune_command）、
  控制指令（0xA3 robot_control）并编码发送。codec 已具备编码能力（HANDOFF §6.1 确认），
  只缺节点接线 + 契约。
  - 验收：bridge 单测覆盖三类下行编码 golden fixture；PTY 台架回读字节一致。
- A2 bridge 上行发布：解码 0x5A/0x5E/0x5B/0x5C/0x5D 后发布为 ROS 话题。
  消息选型（建议）：
  - 裁判数据 → 复用 rm_decision_interfaces（AllRobotHP/RobotStatus/GameStatus）——canonical
    字段名与 mcu_protocol.yaml 完全同名，桥接成本最低，且消灭双轨（见 C1）。
  - vision_state/gimbal_state → auto_aim_interfaces 或新定义轻量 msg（roll/pitch/yaw/aim_xyz/
    small_yaw_* 等），供视觉 tracker 与决策使用。
  - 验收：PTY 注入 0x5A/0x5E golden 帧 → ros2 topic echo 字段一致；新增 smoke 门禁。
- A3 rm_serial_driver 去物理化：serial 读写改为订阅 bridge 话题 / 发布 Target 给 bridge。
  保留其双相机 front/rear 合并、后视 handoff、rune 模式服务、TF 广播（gimbal_link 先保留）。
  - 注意：独立自瞄+旧 MCU 联调场景用「vision standalone」launch（保留旧路径开关参数），
    默认整机路径走 bridge。
- A4 契约与回滚：contracts 增「serial single-writer」条款；模式矩阵允许 vision_standalone
  （无 bridge）与 integrated（有 bridge、无 rm_serial_driver 串口）。回滚 = 切回 standalone 模式。

### 阶段 B：命令链命名统一
目标：一条底盘命令链，无幽灵订阅。

- B1 裁决命名：内部保持 /control/nav_cmd_vel → /control/chassis_cmd_vel（契约已钉死），
  视觉/仿真需要的 /cmd_vel_chassis 与 /cmd_spin 通过 launch remap 产生，不改源码话题名。
  仿真 gz bridge 同步用 remap 接 /control/chassis_cmd_vel。
- B2 /robot_control：由 bridge 从 0xA3 话题或决策层（/tovision→A3）生成；视觉不再订阅
  /robot_control 直连串口路径（A3 之后天然闭环）。
- 验收：六模式门禁 + 新增「命令链端到端」smoke（bench_loopback 已覆盖 PTY 路径）。

### 阶段 C：裁判数据单轨化
目标：一套裁判消息，决策层吃真数据。

- C1 bridge 发布 rm_decision_interfaces（同 A2），视觉侧 rm_serial_driver 相应停发（integrated 模式）。
- C2 bt 改造：decision_node 的 refree_msg（serial_interfaces::Refree）订阅改为新裁判话题；
  若行为树黑板上字段名耦合 Refree，写薄适配或改黑板键。serial_interfaces 中仅保留
  Tovision/Tojudge/Spin 等仍在用的，其余标记 deprecated（不删，冻结）。
- 验收：refree_pub_test 换成真实裁判注入测试；决策层单测过。

### 阶段 D：目标数据链路打通
目标：视觉目标进决策。

- D1 nav_cv_bridge 纳入 launch（integrated 模式必启动）。
- D2 适配节点（新包，建议 perception/target_adapter 或并入 nav_cv_bridge）：
  auto_aim_interfaces/Target（odom 系）→ interfaces/TrackerOutput（base_link 系），
  用 TF 查询 odom→base_link 变换；跟踪丢失时发空/失联语义（fail-closed，不得滞留旧目标）。
- D3 /tracker/radar 来源裁决：本车如无雷达（硬件事实待确认），bt 的 radar 输入保持空并
  明确记录为未装备；有则经 bridge 转发。
- 验收：录包回放（视觉 Target + LIO TF）→ /global_targets 出现且坐标合理；
  无 TF 时目标被抑制（fail-closed 单测）。

### 阶段 E：TF 与相机外参统一
目标：单一 frame 树。

- E1 frame 树：map →（重定位时）odom → base_link → gimbal_link。视觉侧放弃自建 odom
  语义，tracker 输出坐标系改为 base_link（或 odom，与 D2 的 TF 查询一致）。rune/云台角度
  仍用 gimbal 系。timestamp_offset（0.006）保留。
- E2 相机外参：相机序列号 + 动态云台外参进 profile（sentry27.yaml），
  仍缺硬件事实 → 保持 BLOCKED 标注，不阻塞 A–D。
- 验收：TF 树契约（contracts 增 tf 条款）+ rviz 检查；外参补齐后 hardware_smoke 解锁（见 H）。

### 阶段 F：决策层接入与悬空话题清理
目标：bt 真正驱动。

- F1 decision_launch 纳入 modes_launch（integrated 模式，参数 gate：无裁判数据时 fail-closed 空转）。
- F2 /tovision → bridge 0xA3（robot_control）编码，形成决策→MCU 链路。
- F3 /carrot_pose 双发布裁决：bt 的 rune 节点与 hero_mpc_controller 谁发？按语义拆分
  （rune 状态机发大符指向、MPC 发导航目标）或改名，消除双发布。
- F4 trigger_msg/radar_msg 未装备即删订阅或明确空数据路径。
- 验收：六模式 + decision smoke；行为树 tick 日志有输入有输出。

### 阶段 G：统一启动与门禁收口
目标：一条命令起全车。

- G1 顶层 launch：sentry_bringup.launch.py（integrated | standalone | sim 三档），
  参数化 hardware 模式开关；sim 档衔接 run_sim.sh。
- G2 contracts 全量更新 + 新增 integrated 冒烟（全链路话题所有权单发布者断言）。
- G3 更新 STARTUP.md / readme.md / HANDOFF 状态表。
- 验收：fresh clone + colcon build + 六门禁 + 新整合门禁 全绿。

### 阶段 H：实车解锁（依赖硬件事实，代码之外的清单）
- H1 补齐 profile：MCU 固件版本、by-id 设备串、data_bits 实测、看门狗超时、时间同步状态、
  相机序列号与动态外参（清单见 docs/deployment/sentry27-bringup.md）。
- H2 实车验证序列：串口抓帧比对 golden → 自瞄 standalone 联调 → integrated 空转 →
  底盘受控 → 裁判数据通 → 目标进决策 → 全自动链路。每步录包留证。

## 3. 依赖与并行性

- A 是 B/C/D/E 的前置（A 定消息流方向）。A1/A2/A3 内部可并行（codec 已备）。
- B/C/D 在 A 后相互独立，可并行。
- E1 依赖 D2 的坐标系决策；E2 等硬件。
- F 依赖 B/C/D（有数据才有行为）。G 收口全部。H 独立于代码，随时可开始收集。

## 4. 风险与回滚

| 风险 | 缓解 |
|---|---|
| A 阶段破坏独立自瞄联调 | vision_standalone 模式保留 + 门禁双路径 |
| 命名 remap 遗漏幽灵话题 | contracts 单发布者断言 + 全图 smoke |
| bt 黑板字段耦合 Refree 大改 | C2 用薄适配优先，黑板键迁移次之 |
| /tracker/radar 无硬件 | 明确未装备语义，fail-closed 空数据 |
| 门禁对真机事实依赖 | 所有阶段门禁均可在 PTY/录包环境跑 |

## 5. 验收总闸（每阶段结束时执行）

1. `colcon build --symlink-install` 零新错误（两工作区）。
2. `python3 scripts/audit_plan_evidence.py && python3 scripts/runtime_contract_validation.py`
3. `python3 -m unittest discover -s scripts/tests -p 'test_*.py'` 全绿。
4. `python3 scripts/validate_runtime_contracts.py planning/hero2025_nav_bringup/config/contracts`
5. 六个 smoke + 本阶段新增门禁 全绿。
6. 契约/文档同步提交，提交信息沿用 conventional commits。
