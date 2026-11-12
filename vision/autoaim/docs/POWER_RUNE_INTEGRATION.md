# POWER_RUNE 接入偏差记录 + 上车人工核对清单

本文档记录 `rune_engine` 双链开关（`legacy` | `power_rune`）接入时相对上游
SZURPVision/RP-26Rune（commit `7181abb35ffa282356324266427f9cc295f1218b`，
MIT，逐字 vendored 至 `third_party/power_rune/`）的全部已知偏差与未验证假设。

总原则：**算法原样保留、只做接线**。结构正确性已由单测钉死（TF 树、class
映射、rune_cmd golden、NaN/is_ready 分支），但**车体系轴序/角度符号/真实
弹速/内参的物理正确性只能台架确认**——这些全部收敛到本文档的 7 项上车清单。
**本文档不代表已上车验证**：清单中任何一项均未在本仓库内执行，是交付给实车
验证的待办事项。

---

## 1. 双链开关语义（架构事实，非偏差）

- `rune_engine` 键单一语义：`"legacy"`（缺省）| `"power_rune"`。
- 配置落点：`config/plugins/TrackerManager.json:3`、`config/plugins/PlannerControl.json:10`。
- 跨配置一致断言：`PlannerControl::declare()` 内启动校验，TrackerManager.json
  与 PlannerControl.json 的 `rune_engine` 不一致即 `throw std::runtime_error` 中止启动
  （`src/app_plugin/fire_control_system/src/PlannerControl.cpp:115-132`）。
- 线程契约：`process_power_rune` 仅由 TrackerManager 的 process 线程调用
  （`RmTrackerManager.cpp:283`）；`get_rune_data` 仅由 PlannerControl 的 process
  线程调用（`PlannerControl.cpp:284`）。power_rune 接口为单实例全局态
  （`third_party/power_rune/interface/power_rune_interface.cpp` 静态单例），同一时刻
  仅一条 rune 链活跃，开关天然保证。

---

## 2. 偏差记录表

| # | 偏差 | 原实现（上游） | 新实现（本仓库） | 批准理由 | 行为影响 | 落点 |
|---|------|----------------|------------------|----------|----------|------|
| 1 | is_big 判定改为检测侧闩锁 | 上游从 `ecs_data.mode` 直取 `is_big_rune` | 0x5A 协议 `mode` 永不升格 BigRune（`mapping.hpp:34-37` 只产 `SmallRune/AutoAim`），改为 rune 模式内任一帧出现 `class_id==2` → `is_big_rune_=true` 并保持，退出 rune 模式重置 | 协议 `rune_enable` 位不足以表达大小符 | 大符升格由"模式位"变为"检测侧锁存"，无窗口计数；退出 rune 模式即复位 | `src/app_plugin/tracker_manager/src/RmTrackerManager.cpp:242-252`（闩锁）、`:375`（复位）；class 映射 `:262-277` |
| 2 | 0xA6 distance 恒 -1.0 哨兵 | RuneSendData 无距离输出（上游同样不发距离） | `make_power_rune_cmd` 固定 `distance=-1.0`，经 0xA6 下发 | power_rune 弹道在车体系内算目标方位，不产距离 | 下游若消费 distance 会读到 -1.0 | `fire_control/power_rune_cmd.hpp:40`；`RuneSendData` 字段 `third_party/power_rune/interface/power_rune_interface.hpp:29-36`；0xA6 布局 `src/app_plugin/common/protocol/packet.hpp:76-86`。**待 MCU 确认（清单 ⑤）** |
| 3 | 弹道权威切换 + bullet_flying_speed 种子 | 上游 runtime 弹道：`bullet_flying_speed=24.5`、`drag_coefficient=0.42`、`radius=0.7`、`magnus_acceleration=-0.008` | `rune_engine=power_rune` 时弹道权威 = `config/power_rune.json`（`bullet_flying_speed=28.0` 对齐本机；`drag/radius/magnus` 保留上游 runtime 值） | 本机实测弹速 28.0 与上游 24.5 不同 | power_rune 链用 28.0，legacy 链仍用 `TrackerManager.json` rune 块（bullet_speed=28.0/gravity=9.8/resistance=0.01） | `config/power_rune.json:153-167`（rune_ballistic_model）；legacy 权威 `config/plugins/TrackerManager.json:51-61` + `RmTrackerManager.cpp:142-149` |
| 4 | magnus 值：docs-jsonc 样例 vs runtime | 上游文档样例 `docs/power_rune.jsonc` 写 `magnus_acceleration=0.0025`，但上游 runtime `config/power_rune.json` 实为 `-0.008` | 本仓库种子采用 runtime 值 `-0.008`（runtime 胜出） | 文档样例与 runtime 不一致，以 runtime 为准 | 无（与上游 runtime 一致） | `third_party/power_rune/docs/power_rune.jsonc:208`（0.0025）vs 上游 `config/power_rune.json:158`（-0.008）；本仓库 `config/power_rune.json:164` |
| 5 | is_ready 门 + NaN/Inf 防护 | 上游 `fire_advice = is_enable_fire && is_find_buff && m_latest_ecs->is_ready`；非有限角度 → 全零拒绝 | `make_power_rune_cmd` 逐字对齐：`fire_advice = is_enable_fire && is_find_buff && (has_ecs ? ecs.is_ready : false)`；`is_find_buff==0 \|\| !isfinite(yaw) \|\| !isfinite(pitch)` → 全零 + fire_advice=false + distance=-1 | 上游 RunePlannerControl.cpp:92-93,104-114 语义；RuneSendData.yaw/pitch 为 float，收敛前可为 NaN，try/catch 接不住 | 未 ready 不发火但角度照常计算；NaN/Inf 拒绝下发 | `fire_control/power_rune_cmd.hpp:43-44`（防护）、`:51-52`（is_ready 门） |
| 6 | yaw/pitch 符号：同号映射（工程默认） | 上游 `result.yaw = from_rad(-rune_data.yaw)`（yaw 取负） | 本仓库 `yaw = wrapAngle(send.yaw)*180/π`、`pitch = send.pitch*180/π`（同号） | 上游车体系定义与本机 odom 系不同，取负结论不可直接移植；同号仅为工程默认，非推导结论 | 若符号反，云台 yaw 方向镜像；整体取负即可修复 | `fire_control/power_rune_cmd.hpp:47-48`；上游对照 `RunePlannerControl.cpp:100`。**台架三点复核（清单 ④）** |
| 7 | TF 车体系轴序假设（未证物理正确） | 上游 `vehicle_from_ecs=(0,1,0;0,0,-1;-1,0,0)` 固定轴置换 + `gimbal_from_camera` 固定光学旋转 | 逐字复刻：`buildRuneTfTree` 照抄上游 5 帧树与全部数值常量（car_frame 基座 + car→ecs_world 置换 + ecs_world→gimbal 每帧 + gimbal→camera 光学旋转 + car→unbiased_camera 每帧） | 上游逐字复刻要求（禁止用本机 makeOdomToGimbal 语义替代）；结构正确性由单测钉死，物理正确性未证 | 轴置换错误 → 系统性抬/低头偏差；符号错误 → 镜像；两者需台架区分 | `rune_tf_adapter.cpp:26-29`（置换）、`:48-52`（光学旋转）；`rune_tf_adapter.hpp:79-80`（gimbal_bias 默认单位阵、camera_offset 默认 `(-0.1285,0,0.0441)`）；上游 track.json 标定 `X_rotation_angle=-0.69`（本仓库未采用）。**台架验证（清单 ③）** |
| 8 | gimbal_bias G_R_G_true 种子 = 单位阵 | 上游自有标定值 `G_R_G_true.X_rotation_angle=-0.69`（在其 track.json） | 本仓库 `config/power_rune.json` 的 `G_R_G_true` 种子 `{Y_rotation_angle:0, X_rotation_angle:0}`（单位阵起步） | 上游标定值是其实车标定结果，不可移植 | gimbal 标定偏差未补偿，需本机上车标定 | `config/power_rune.json:26-30`；上游 `track.json:2-4`。**清单 ③ 内一并标定** |
| 9 | A/B 两链内参口径差 | legacy rune 链用全幅 `camera_info.yaml` 内参跑 ROI 裁剪后的 1440×800 帧（历史行为） | power_rune 种子用裁剪帧内参 `cy' = cy − 112`（AOI offset_y=112） | 裁剪帧 cx/fx/fy 不变，仅 cy 需平移 | A/B 对打命中率对比含内参口径因素，解读需知 | 全幅 `camera_info.yaml:6-14`（cy=554.57439）；裁剪 `config/power_rune.json:13`（cy=442.57439）；AOI `config/plugins/CameraManager.json:5-8`（roi_offset_y=112, 1440×800） |
| 10 | camera.width/height 遗留键 | 上游配置含 `camera.width/height=1440/1080` | 本仓库保留上游原值 `1440×1080`（未改） | 代码从不读取这两键（PnPVariable 只读 `camera.cam`/`camera.dis`），无害 | 无 | `config/power_rune.json:4-5`；`third_party/power_rune/config/PnPVariable.hpp:10-11`（仅 `cam`/`dis`） |

> 说明：表内 10 项 = 任务的 9 个事实（第 4 项 magnus 样例-vs-runtime 与第 8 项
> gimbal_bias 种子从事实 4/7 中拆出单列，便于逐项登记）。回滚方式见各"落点"：
> is_big 闩锁回滚 = 改回 mode 直取；符号回滚 = 同号取负。

---

## 3. 上车人工核对清单（7 项，全部未执行，待实车验证）

> 每项给出**可执行步骤**与**通过/失败判据**。本清单是"带外人工步骤"，不是本计划
> 的合并门——无设备阶段不等待台架结果，但上线前必须逐项过。

### ① 前端相机裁剪帧内参核对（cy−112、fov/畸变实拍验证）

- 步骤（上车核对）：
  1. 确认 `config/plugins/CameraManager.json:5-8` 的 `roi_offset_y=112`（裁剪起点），据此推 `cy' = 554.57439 − 112 = 442.57439`（`camera_info.yaml:13` 全幅 cy）。
  2. 实拍：将已知尺寸标定板（棋盘格/圆点）置于裁剪 ROI 内，用 OpenCV `calibrateCamera`（或角点重投影）反解裁剪帧内参。
  3. 对比 `config/power_rune.json:13` 的 `camera.cam`（fx/fy/cx/cy）与实测裁剪帧内参；核对 `dis` 畸变系数（`config/power_rune.json:22`）在裁剪帧上的适用性。
- 通过判据：fx/fy/cx/cy 与实测裁剪帧内参相对误差 < 1%；重投影误差 < 0.5px；fov 与镜头标称一致。
- 失败判据：cy 偏离实测 > 2px（说明 `roi_offset_y` 或全幅 cy 有误）；或畸变系数在裁剪帧边缘产生系统性畸变残差。

### ② 弹速实测并更新 power_rune.json（bullet_flying_speed/drag/magnus）

- 步骤（上车实测）：
  1. 用测速仪/高速相机实测发射器弹速（多发射样取均值）。
  2. 更新 `config/power_rune.json:160` 的 `bullet_flying_speed`（当前种子 28.0）。
  3. 实弹打靶拟合 `drag_coefficient`（`config/power_rune.json:155`，0.42）与 `magnus_acceleration`（`:164`，-0.008）；`grivaty`（`:161`）用当地重力值。
- 通过判据：更新后实测落点与模型预测偏差在可接受范围（如 2m 距离 < 10mm）；`bullet_flying_speed` = 实测均值。
- 失败判据：实测弹速与 28.0 偏差 > 10% 而未更新 → 弹道解算系统性超前/滞后。

### ③ TF 轴序/重力方向验证

- 步骤（上车验证）：
  1. 将能量机关（符）置于机器人已知方位（如正前方 0°、与云台水平等高）。
  2. 运行 `rune_engine=power_rune`，观察 `get_rune_data → make_power_rune_cmd` 输出的 pitch 抬升方向是否与重力一致（符在相机光轴下方 → pitch 应抬升）。
  3. 符绕机器人做水平圆周运动，观察 yaw 输出是否随方位角单调变化。
- 通过判据：pitch 抬升方向与重力一致；yaw 随符方位单调变化（无跳变/反向）。
- 失败判据（**区分记录**）：轴置换错误 → 系统性抬/低头偏差（pitch 恒偏一固定角）；符号错误 → 镜像（yaw 随方位反向）。两者机制不同，须分别定位并记录，不可混为一谈。

### ④ yaw/pitch 符号三点台架验证

- 步骤（上车台架验证）：
  1. 台架固定符，采集三点：目标左移 / 右移 / 抬高。
  2. 每次记录 `make_power_rune_cmd` 输出到 0xA6 的 yaw/pitch（`fire_control/power_rune_cmd.hpp:47-48` 同号映射），观察云台实际响应方向。
  3. 若方向反：整体取负（yaw 与 pitch 同时取负），并同步更新本文档（偏差表 #6）与 golden 测试（`tests/rune_power_mode_test.cpp`）。
- 通过判据：左移 → yaw 按约定方向变化且云台同向；右移 → yaw 反向；抬高 → pitch 增大；三点方向一致。
- 失败判据：任一点方向反 → 取负后复测；取负后仍不一致 → 排查 TF 轴序（清单 ③）而非符号。

### ⑤ 与 MCU 确认 0xA6 distance 字段是否消费

- 步骤（上车联调确认）：
  1. 抓取 0xA6 帧（`SendPacketRune`，`src/app_plugin/common/protocol/packet.hpp:76-86`），确认 `distance` 恒为 -1.0 哨兵。
  2. 与 MCU 侧确认 0xA6 `distance` 字段是否被读取/消费。
- 通过判据：MCU 确认不消费 → `distance=-1.0` 哨兵可保留；MCU 确认消费 → 需从 TF 侧补算距离（car 系下目标距离，在 `buildRuneTfTree` 车体系内求）。
- 失败判据：MCU 消费 `distance` 但收到 -1.0 → 弹道/火控异常，必须补算后才能上线。

### ⑥ A/B 对打流程（rune_engine 切换 legacy/power_rune 各一轮对比命中率）

- 步骤（上车对打）：
  1. 保持硬件/相机/协议字节不变，仅切换 `config/plugins/TrackerManager.json:3` 与 `config/plugins/PlannerControl.json:10` 的 `rune_engine`（两处必须同值，否则启动中止）。
  2. legacy 与 power_rune 各打一轮（相同符、相同发数），记录命中率。
  3. 对比命中率时注意内参口径差（偏差表 #9：legacy 全幅内参跑裁剪帧 vs power_rune cy−112）。
- 通过判据：两链均稳定命中，可对比优劣；power_rune 不劣于 legacy 或达到预期。
- 失败判据：命中率显著异常时，优先排查内参口径（①/③）与符号（④）后再下结论。

### ⑦ 大符台架验证 is_big 闩锁升格与 LM-IRLS 拟合收敛日志

- 步骤（上车台架验证）：
  1. 台架使用大符，运行 `rune_engine=power_rune`，观察日志中 is_big 闩锁是否在 id==2 检出首帧升格并保持（`RmTrackerManager.cpp:242-252`）。
  2. 观察 `big_phase_motion_estimate` 的 LM-IRLS 迭代是否收敛（`config/power_rune.json:91-124` 相关收敛指标/日志）。
- 通过判据：id==2 首帧后 `is_big_rune_=true` 且不回落（退出 rune 模式前）；LM-IRLS 在窗口内收敛（残差下降到阈值）。
- 失败判据：is_big 未升格（大符检出 id!=2）或收敛发散（残差震荡）→ 检查大符检出分类与 `big_phase_motion_estimate` 初值。

---

## 4. THIRD_PARTY_NOTICE 状态

`third_party/power_rune/THIRD_PARTY_NOTICE.md` 当前记录**零本地偏离**（sources 逐字
vendored，`diff -rq` 对上游 SHA 树为空）。经本次核对仍为真：接入所需改动全部落在
插件层（`src/app_plugin/`）与 `config/`，未改 `third_party/power_rune/` 内任何源文件。
若未来因编译必需改动 vendored 源码，须逐处登记于该 NOTICE（file/line/reason），
并同步更新本文档。

## 5. 证据与回滚

- 结构正确性证据（已提交）：`tests/rune_tf_test.cpp`（TF 树结构 + 置换矩阵逐元素断言，
  仅证结构不证物理正确性）；`tests/rune_power_mode_test.cpp`（class 映射/is_big 闩锁/
  rune_cmd golden，含 NaN/Inf/is_ready 分支，T5 交付）。
- 回滚锚点：`rune_engine` 改回 `legacy`（两 JSON 同值）即完整回到旧链；legacy 链代码
  路径零改动，既有测试全绿为该回滚的回归闸门。
- 物理正确性（轴序/符号/弹速/内参）无自动化证据，全部交由上文 7 项上车清单。
