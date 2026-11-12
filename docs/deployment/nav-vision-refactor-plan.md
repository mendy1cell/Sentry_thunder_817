# 导航与视觉改造执行计划（2026-11-12）

本文件是给执行改动的 agent 用的操作手册。按阶段、按任务编号执行，**不得自行扩大范围、调换顺序或替换方案**。遇到本文没有覆盖的情况，停下来报告，不要猜。

---

## 0. 通用规则（每个任务都适用）

### 0.1 用户硬约束
1. **不得让重规划变得更频繁。** 用户实测：重规划多 → 舵轮抖。任何改动都只能减少或保持全局重规划和 MINCO 重解的次数。
2. **不得把行为变得过度保守。** 新增的安全层默认不能让车明显变慢或更早停车；拿不准时做成参数，默认值保持现有行为。
3. **不得延长 dog_map 的障碍记忆。** 场地变化快，障碍留久了会把车困住。只允许让"已经观测不到的障碍"更快消失。
4. **全局 costmap 不接先验地图**（用户 2026-11-12 决定）。不要打开 `use_map_server`，不要改 static_layer。
5. 设计最高速度 2 m/s；当前现场限速 0.5 m/s，阶段 5 之前不改速度上限。
6. 云台扫描模式常开、转速固定（约 -1.0 rad/s），base_link 和雷达跟着云台一直转。不能假设 base_link 朝向稳定。
7. 下位机固件只用 0xA4 的 linear x/y，angular_z 不会到底盘。

### 0.2 工作方式
- 实现 agent 只改代码和测试，**不提交 git、不写 `docs/CHANGELOG.md`**。
- 审核方（主会话）负责：读 diff、自己重新编译和跑测试、写 CHANGELOG、决定是否提交。
- 每批改动在 `docs/CHANGELOG.md` 追加一条，格式照抄已有条目（最新在上，放在"待办"之后）：起因 / 改动 / 验证 / 未验证。
- 每个任务完成时报告：改了哪些函数（带行号）、新增的测试名、`colcon test-result` 的总数，以及不确定的地方。

### 0.3 编译与测试命令
```bash
cd /home/ben/VSG/Sentry_thunder_817
source /opt/ros/jazzy/setup.bash && source install/setup.bash
colcon build --packages-select <包名> --cmake-args -DCMAKE_BUILD_TYPE=Release
colcon test --packages-select <包名>
colcon test-result --test-result-base build/<包名> --verbose
```
- `pb_minco_smoother` 的 11 个 skipped 都是 cppcheck，属正常。
- `pytest scripts/tests` 有 3 个既有失败（LIO 导入清单），与本计划无关，不要去修。
- 改了 `hero2025_nav_bringup` 里的 YAML 或 XML 后，必须重新 build 这个包，install 目录才会更新。

### 0.4 录包分析工具（`~/bag_analysis/`）
- 提取：`python3 ~/bag_analysis/extract2.py <包目录或mcap> ~/bag_analysis/<名字>.pkl`（约 5 s）。
- 零速起步统计：`zr185.py <pkl>`；参考点与车的距离：`hook185.py <pkl>`。
- `traj.py` 里的 `Traj` 类可以按时间求 MINCO 轨迹的位置、速度、加速度。
- 基线录包：`/home/ben/bag/nav_185258`（导航接管段 104–158 s），已提取为 `nav_185258.pkl`。
- 分析脚本一律放在 `~/bag_analysis/`，不要放 `/tmp`。

---

## 阶段 0：MINCO 零速重启（代码已完成，等待实车验证）

**状态**：已实现，没有提交。40 个测试通过，已写入 CHANGELOG（2026-11-12 条目）。备份 patch：`~/nav_plan_patches/minco_time_handoff_2026-11-12.patch`。

**改了什么**（`navigation/pb_minco_smoother`）：
- 头状态取上一条轨迹在 `t_solve` 时刻的位置、速度、加速度（`warm_start.hpp` 的 `selectHandoff`），轨迹的 `start_time = t_solve`。
- 车离参考点超过 `trajectory_continuity_threshold`（0.4 m）时，才重置为"机器人位置 + 实测速度 + 零加速度"。
- `processPath` 用 `firstPathIndexAfterHead` 拼接，在 1 m 搜索窗内找起点在路径上的位置，防止航点往回折。

**待做（只能在用户提供新录包后进行）：**
1. 提取新录包，运行 `zr185.py` 和 `hook185.py`。
2. 验收标准：
   - 导航接管时段内，"v=0 起步而上一条轨迹参考速度 > 0.2 m/s"的次数为 0。基线是 60 s 内 35 次。
   - 进入"重置为实测"分支的次数，每分钟不超过 2 次（日志关键字"机器人偏离参考轨迹"，注意 rosout 会丢消息）。
   - 轨迹起点附近没有回头段：取每条轨迹前 0.5 s，速度方向与 0.5 s 处速度方向的夹角不超过 90°。
3. 全部通过后，由审核方提交。没有通过，就报告数据，**不要自行改阈值**。

**本阶段完成前，不要改 `pb_minco_smoother`。**

---

## 阶段 1：小改动（减少无效重规划、修限幅和残留障碍）

四个任务互相独立，可以分给不同 agent 并行做，但每个任务都单独验收。

### 任务 1.1：IsPathValid 加连续失败判定

**证据**：nav_185258 的 167 次全局重规划中，133 次（80%）是 IsPathValid 失败触发的。车静止时也有每秒 0.46 次，原因是障碍边缘格子在 99 和未知之间闪烁。

**现状**：
- 文件：`navigation/hero2025_nav_bringup/behavior_trees/navigate_to_pose_w_replanning_and_recovery.xml` 第 15–29 行。`KeepOrReplanGlobalPath` 这个 Fallback 中，`IsPathValid` 一失败就重新调用 `ComputePathToPose`。
- Jazzy 自带的 `IsPathValidCondition` 只有 `path` 和 `server_timeout` 两个端口，没有阈值或去抖参数。服务 `nav2_msgs/srv/IsPathValid` 返回 `is_valid` 和 `invalid_pose_indices`。
- 自定义 BT 节点放在 `navigation/pb_nav2_plugins/src/bt_nodes/`（已有 `is_stuck_condition.cpp`），在 `pb_nav2_plugins/CMakeLists.txt` 里用 `ament_auto_add_library` 注册，并加到 `nav2_params.yaml` 的 `bt_navigator.plugin_lib_names`。**不要**把 Nav2 自带的节点写进这个列表，注释里说明了会重复注册导致崩溃。

**要做的**：
1. 新增 BT 条件节点 `IsPathValidDebounced`（库名 `pb_is_path_valid_debounced_bt_node`）：
   - 端口：`path`（输入）、`consecutive_failures`（默认 3）、`check_ahead_distance`（默认 3.0 m）、`server_timeout`（默认与 Nav2 自带节点相同）。
   - 每次 tick 调用 `/planner_server` 的 `is_path_valid` 服务，服务名用 Nav2 自带节点的默认值，并通过读 `/opt/ros/jazzy/include/nav2_behavior_tree/plugins/condition/is_path_valid_condition.hpp` 和对应源码核实。
   - 只把落在路径前 `check_ahead_distance` 米以内的无效点算作失败。"前方"是从路径上离机器人最近的点开始，沿路径累计的弧长；机器人位置从 TF 取 `map→base_link`。
   - 连续 `consecutive_failures` 次失败才返回 FAILURE，否则返回 SUCCESS。
   - 输入的 path 一变（用 header.stamp 加 poses.size() 判断），计数清零。
   - 服务超时或不可用时返回 SUCCESS 并打节流 WARN（不能因为服务问题触发重规划），同时计数不增加。
2. XML 里把 `<IsPathValid path="{global_path}"/>` 换成新节点，其余不动。
3. 测试：写一个纯函数 `countBlockingAhead(path, robot_xy, invalid_indices, ahead_m)` 并做单测，覆盖这几种情况：无效点在前方/后方/超出距离、路径为空、机器人不在路径上。计数和清零逻辑也写成可单测的小类。

**验收**：
- 编译通过，新单测通过，`bt_navigator` 能加载新的 XML。检查方法：启动仿真，或者至少用 `ros2 run` 起 bt_navigator 加载这棵树，不报未注册节点。
- 用新录包统计：导航接管段每分钟 `/plan` 消息数比基线下降。基线约 0.81 Hz，其中 80% 由失败触发。
- **禁止**：调大 `PathExpiringTimer` 以外的任何重规划频率；把 `consecutive_failures` 默认值设到 5 以上（真被挡住时反应太慢）。

### 任务 1.2：目标点在膨胀区时只吸附一次

**证据**：目标点 (6.57, 12.05) 所在格子大约每 0.6 s 在未知和 99 之间翻转。Smac 的 `tolerance: 0.5`（`nav2_params.yaml:164`）让终点每次规划漂动最多 0.45 m；140–156 s 出现 5 次路径长度是直线 3–6 倍的绕路。

**要做的**：
1. 新增 BT 动作节点 `SnapGoalOnce`（放在 `pb_nav2_plugins`，单独的库）：
   - 输入端口：`goal`；输出端口：`output_goal`；参数端口：`search_radius`（默认 0.5，与 Smac tolerance 一致）、`max_cost`（默认 128）、`costmap_topic`（默认 `global_costmap/costmap_raw`）。
   - 只在目标变化时计算一次（位置差超过 1 cm 或 header.stamp 改变才算变化），其余 tick 原样输出缓存的结果。
   - 目标格子可以接受的条件：代价 < `max_cost`，或者等于 255（未知，因为 `allow_unknown: true`）。可以接受就原样输出；否则在 `search_radius` 内找离原目标最近的可接受格子，输出它的中心，朝向沿用原目标。找不到就原样输出。
   - costmap 没收到时原样输出并打 WARN。
2. XML：`ComputePathToPose goal="{goal}"` 改成 `goal="{snapped_goal}"`，前面插入 `<SnapGoalOnce goal="{goal}" output_goal="{snapped_goal}"/>`，放在 `RateController` 里、`KeepOrReplanGlobalPath` 之前。`GlobalUpdatedGoal` 仍然看原始 `{goal}`。
3. 不要改 Smac 的 `tolerance`。
4. 单测：纯函数 `snapGoal(grid, goal, radius, max_cost)`，覆盖这几种情况：目标可接受、目标在膨胀区且附近有空闲格、半径内全不可接受、目标在地图外、未知格子算可接受。

**验收**：
- 单测通过，树能加载。
- 新录包中，同一个目标期间相邻两次 `/plan` 的终点漂移 p95 小于 0.1 m（基线最大 0.45 m）。

### 任务 1.3：速度和加速度限制统一来源

**现状**（`navigation/hero2025_nav_bringup/config/nav2_params.yaml`）：

| 位置 | 参数 | 值 |
|---|---|---|
| 第 65–67 行，MPC `FollowPath` | `max_velocity` / `max_omega` / `max_acceleration` | 0.5 / 1.5 / 3.0 |
| 第 216–217 行，MINCO | `max_vel` / `max_acc` | 0.5 / 3.0 |
| 第 283–288 行，velocity_smoother | `max_velocity` / `max_accel` / `max_decel` | [3.0, 3.0, 3.5] / [2.0, 2.0, 5.0] / [-2.0, -2.0, -5.0] |

**证据**：
- MPC 输出加速度 p99 为 6.8 m/s²（104–158 s），平滑器在约 8% 的样本里起限幅作用。
- MINCO 参考速度在 25% 的样本里超过 0.5（最大 0.62）。

**要做的**：
1. **先问用户再定数值。** 默认建议：以速度平滑器作为最终限幅，MINCO 的 `max_acc` 和 MPC 的 `max_acceleration` 都设成 2.0（等于平滑器每个轴的限值），速度上限保持 0.5。平滑器的 `max_velocity` x/y 设成 `max_vel × 1.1`。用户没有确认就不改数值，只做第 2、3 步。
2. 在 `scripts/tests/` 新增契约测试 `test_nav_limits_consistency.py`，读 `nav2_params.yaml` 和 `nav2_params_sim.yaml`，断言：
   - MPC `max_velocity` == MINCO `max_vel`；
   - MPC `max_acceleration` == MINCO `max_acc` ≤ 平滑器 `max_accel` 的 x/y；
   - 平滑器 `max_velocity` 的 x/y ≥ MINCO `max_vel`。
   照抄已有契约测试的写法（`scripts/tests/` 下找 `test_*contract*`）。
3. 查清 MINCO 参考速度为什么会超过 `max_vel`：看优化器里速度约束是惩罚项还是硬约束、权重是多少，以及 `processPath` 梯形规划的峰值。修复要求：轨迹密集采样后，任意时刻 |v| ≤ `max_vel × 1.02`。可以加大惩罚权重，或者在优化后检查、不满足就整体时间拉伸。加单测：构造一条急转弯路径，检查结果满足这个上限。
4. 查清 MPC 输出为什么出现加速度尖峰：看 `hero_mpc_controller` 里 acados 模型的加速度约束是否生效（`mpc_wrapper.cpp`、`model/` 目录），以及初始速度 `selectInitialVelocity` 用的是上一次指令还是实测。**只报告原因，不改**，由审核方决定。

**验收**：契约测试通过；MINCO 速度上限单测通过；第 4 步的原因报告附代码行号。

### 任务 1.4：已经观测不到的障碍要消失

**现状（已核实）**：
- `navigation/dog_map/src/node.cpp`：
  - 第 154 行：没有新帧（`unfinished_frame_cnt == 0`）就直接返回，不发布。
  - 第 179 行：只有 `occ_pc` 非空才发布 `rog_map/inf_occ`，所以障碍全部消失时一帧空点云都不发。
- `navigation/fast_layer/src/fast_Layer.cpp`：
  - `pointCloudCallback`（第 131–161 行）只替换 `cloud_`，不记录时间。
  - `updateBounds`（第 34 行起）每次都把最后一帧点云重新标成 LETHAL。
- 合起来的后果：障碍消失，或者雷达/LIO 卡住时，最后一帧障碍会永久留在两个 costmap 里。

**要做的**：
1. dog_map：去掉第 179 行的非空判断，空点云也要发布（header 照常填）。第 154 行"没有新帧就不发布"的行为**保持不变**。
2. fast_layer：
   - 新参数 `max_cloud_age`，单位秒，默认 0.5，≤ 0 表示关闭检查。
   - 在 `pointCloudCallback` 里记录接收时刻，用节点时钟。
   - `updateBounds` 里如果"当前时刻 − 接收时刻 > max_cloud_age"，按空点云处理，但仍然要把上一次标记过的范围纳入更新范围，这样旧障碍才会被清掉。这部分现有逻辑在第 47–53 行，不要破坏。
3. **不要改** `frame_save` 和任何障碍记忆长度。
4. 测试：fast_layer 目前没有测试目录，新增 gtest。把"根据接收时刻和当前时刻判断是否过期"抽成纯函数测试即可，不用起 costmap。

**验收**：
- 两个包编译通过，新测试通过。
- 仿真里放一个障碍再移走，0.5 s 内两个 costmap 里对应格子不再是 LETHAL。方法：订阅 `local_costmap/costmap_raw` 检查。没有条件跑仿真就写明"未验证"。

---

## 阶段 2：dog_map 进容器、地图共享

**前提**：阶段 1 已在实车验证通过。

### 任务 2.1：先测 Nav2 组合模式（不改代码，用户在车上操作）

审核方把下面的步骤交给用户执行，agent 不需要做什么：
1. 平时的启动命令加上 `use_composition:=true`。这个开关在 `navigation/hero2025_nav_bringup/launch/navigation_launch.py:125`，默认 False。打开后 Nav2 各服务器加载到 `nav2_container`；dog_map（第 189 行）仍然是独立进程。
2. 运行 5 分钟导航，记录：
   - `pidstat -u -p $(pgrep -d, -f "nav2_container|dog_map_node|controller_server|planner_server|smoother_server") 1 60 > ~/pidstat_comp.txt`
   - 关掉组合模式再记录一次作为对照。
3. 按 nav_185258 的话题列表各录一个包。

验收：组合模式下导航正常完成到点，没有崩溃；两次 CPU 对比交给审核方。

### 任务 2.2：dog_map 地图作为进程内共享对象

**前提**：任务 2.1 证明组合模式稳定。**开工前由审核方向用户确认。**

**设计（不得更换方案）**：
1. 把 `navigation/dog_map` 的核心（`OccMap`，`src/occ_map.cpp` 和 `include/dog_map/occ_map.hpp`，以及点云预处理）拆成一个不依赖节点的库目标 `dog_map_core`。
2. 新建进程内单例 `DogMapRegistry`：
   - `std::shared_ptr<DogMapRuntime> acquire(rclcpp::Node::SharedPtr host, params)`：第一次调用时创建，并在宿主节点上建点云订阅和更新线程；之后的调用返回同一个实例。内部用 `std::weak_ptr` 管理。
   - 更新线程：沿用现有的 50 ms 周期和处理流程（帧计数、SOR、`Update`、`PubRes`），线程独立，不占 Nav2 的执行器。
   - 结果发布为 `std::shared_ptr<const OccSnapshot>`，内容是 2D 占据点集加时间戳。用互斥锁保护的指针交换，读方只拷贝指针。
   - `rog_map/inf_occ` 话题保留，但只在有订阅者时发布（用 `get_subscription_count()`），给 RViz 用。
3. fast_layer 增加参数 `source: topic | shared`，默认 `topic`，也就是现有行为。为 `shared` 时，在 `onInitialize` 里通过 Registry 拿快照，`updateBounds` 读快照，并沿用任务 1.4 的过期检查。
4. 启动：
   - `use_composition:=true` 并且新参数 `dog_map_shared:=true` 时，不再启动独立的 `dog_map_node`。
   - 两个 costmap 的 fast_layer 设为 `source: shared`。
   - 其余组合保持原样。
5. MINCO 读快照（任务 2.3）不在本任务内。

**验收**：
- 打开和关闭共享模式，costmap 内容一致：同一录包回放，两种模式下 `local_costmap/costmap_raw` 的 LETHAL 格子集合差异小于 1%。
- CPU 对比优于任务 2.1 的组合模式基线。
- 只关掉 `dog_map_shared` 时，行为和现在完全一样。

### 任务 2.3：MINCO 直接读地图快照，加脏标记

MINCO 的 ESDF 在 `pb_minco_smoother` 里从 `costmap_raw` 生成（`minco_smoother.cpp` 约 521 行附近的 `CostmapSubscriber`，以及 ESDF adapter）。

**详细设计（2026-11-12 补充）：**
1. 新参数 `obstacle_source: costmap | dog_map_shared`，代码默认 `costmap`（现有行为）；YAML 里设为 `dog_map_shared`。只有在组合模式下（与 dog_map 同进程）才有效；取不到快照时，退回 costmap 方式并打节流 WARN。
2. `dog_map_shared` 模式：从 `dog_map::SnapshotRegistry::latest()` 取 2D 占据点集，在 MINCO 现有的 ESDF ROI 内栅格化，再算 ESDF。分辨率、ROI 范围和膨胀半径（机器人半径）必须和现有 costmap 路径得到的障碍语义一致：占据点按 `robot_radius` 膨胀后视为障碍，未知视为空闲（与现有 `UnknownCellsAreFreeSpace` 测试一致）。
3. 脏标记：缓存上一次 ESDF 的（快照 version、ROI 原点、尺寸）。三者都没变就直接复用，不重算。costmap 模式下同样加缓存，键用 costmap 的时间戳加 ROI。
4. 测试：同一组障碍点分别通过 costmap 路径和快照路径生成 ESDF，在 ROI 内逐格比较，距离差不超过一个栅格；version 不变时第二次调用不重算（用计数器验证）。

### 阶段 3 详细设计（2026-11-12 补充，执行时以此为准）

目标：MINCO 的重解和全局重规划都只在需要时才发生，正常行驶时次数比现在少。

**3.1 新 BT 条件节点 `IsTrajectoryStillGood`**（放在 `pb_nav2_plugins`，单独的库）
- 订阅 MINCO 多项式轨迹话题（`/smoother_server/minco_polynomial_trajectory`，消息类型以 `hero_mpc_controller` 订阅的为准）和 `local_costmap/costmap_raw`。
- 输入端口：`global_path`（黑板上的 `{global_path}`）、`check_horizon`（默认 4.0 s）、`max_age`（默认 1.0 s）、`min_remaining`（默认 3.0 s）、`lethal_cost`（默认 253）、`enabled`（默认 true；false 时恒返回 FAILURE，即每次都重解，等同于旧行为）。
- 以下任一情况返回 FAILURE（表示需要重解 MINCO），否则返回 SUCCESS：
  1. 还没收到轨迹；
  2. `global_path` 的 header.stamp 或点数，和上一次返回 FAILURE 时记录的不同（全局路径换了）；
  3. 轨迹年龄（now − start_time）> `max_age`；
  4. 轨迹剩余时长（start_time + 总时长 − now）< `min_remaining`，并且轨迹终点不是全局路径终点（离终点 0.2 m 以内算终点）；
  5. 在 [now, now + check_horizon] 内按 0.05 s 采样，有任何一点所在 local costmap 格子的代价 ≥ `lethal_cost`（255 未知视为安全，超出 costmap 范围视为安全）。
- 纯逻辑（按时间采样多项式、判定）写成不依赖 ROS 的函数，并写单测。

**3.2 BT 结构**（`navigate_to_pose_w_replanning_and_recovery.xml`，在任务 1.1/1.2 的基础上改）
- 去掉 `PathExpiringTimer seconds="2.0"`，全局路径只在目标变化或 `IsPathValidDebounced` 失败时重算。
- 把 `TruncatePathLocal` + `SmoothPath` 包进 Fallback：
  ```
  <Fallback name="KeepOrResmooth">
    <IsTrajectoryStillGood global_path="{global_path}"/>
    <Sequence>
      <TruncatePathLocal .../>   (参数不变)
      <SmoothPath .../>          (参数不变)
    </Sequence>
  </Fallback>
  ```
- RateController 仍为 5 Hz，只决定检查频率。正常行驶时 MINCO 重解约 1 Hz（由 `max_age` 决定），遇到新障碍时下一次检查（≤ 0.2 s）就会重解。
- 回退开关：XML 注释里写明 `enabled="false"` 加上恢复 `PathExpiringTimer` 就是旧行为。

**3.3 MPC 延迟补偿**（`navigation/hero_mpc_controller`）
- 新参数 `delay_time`（默认 0.02 s；nav_185258 实测底盘响应滞后不超过约 20 ms）。
- 设置初始状态时，用上一周期发出的速度指令把位置外推 `delay_time`；参考轨迹采样时间同样后移 `delay_time`（`t_current + delay_time`）。`delay_time = 0` 时行为必须与现在完全一致（写单测）。
- **指令整形（修 MPC 加速度尖峰，任务 1.3 查明的原因）**：现在发给底盘的指令是第 `lookahead_stage`（=1）步的预测状态，MPC 步长 0.05 s，而控制周期是 0.02 s（50 Hz），所以每个周期指令最多变化 `a_max × 0.05`，相当于 2.5 倍的加速度上限（实测 p99 6.8 m/s²）。改为：指令速度 = 初始速度 + 第 0 步控制量（加速度）× 实际控制周期（用 `controller_frequency` 算出，或用两次调用的实测间隔，并限制在 [0.01, 0.05] s）。新参数 `command_from_control_input`（默认 true；false 恢复按 `lookahead_stage` 取状态的旧做法）。单测：恒定加速度下，相邻两个周期的指令差 ≤ a_max × 控制周期 + 1e-6。
- 参考航向角：开启 `enable_yaw_tracking` 时，参考 yaw 序列相对当前 yaw 做 ±π 展开（`angles::shortest_angular_distance` 累加），避免跨 ±π 时转一整圈；关闭时行为不变。

**3.4 不做的事**：不加"局部重搜路径"这一级（MINCO 本身用 ESDF 避障，局部绕障由 MINCO 重解完成；全局路径被挡由 1.1 负责）。不复制 rose 中线程间不加锁的写法。

---

## 阶段 3：按"轨迹前方会不会撞"来触发重规划（借鉴 rose_navigation）

**前提**：阶段 1、2 完成并实车验证（2026-11-12 用户已改为一次性实现，见决策表）。详细设计见上面"阶段 3 详细设计"。原定方向：
- 去掉 `PathExpiringTimer seconds="2.0"` 的定时全局重规划。改成每个周期检查当前 MINCO 轨迹未来约 4 s 内是否碰撞，碰撞才重规划。
- 重规划分三级：只重做 MINCO → 局部重搜路径 → 全局重搜。
- 安全范围内保持旧轨迹不重解，MINCO 的重解次数要**下降**。
- MPC 增加 `delay_time` 延迟补偿，参考航向角做 ±π 展开。
- 参考实现：`/home/ben/ref/rose_navigation`（只读，不要编译运行）。其中 `rose_planner.cpp` 约 520–600 行是分级重规划，`map/esdf.cpp` 38–48 行是脏标记。**不要照抄** rose 中线程间不加锁的写法。

---

## 阶段 4：视觉换成 AutoAim_Thunder_826，通过共享内存连接 hardware_bridge

可以和阶段 1–3 并行。涉及两个仓库：
- 导航仓库：`/home/ben/VSG/Sentry_thunder_817/common/sentry_hardware_bridge`
- 视觉仓库：`/home/ben/VSG/AutoAim_Thunder_826`，分支 `feat/gen2-single-net-detector`，提交 46a7b4b。`models/rm2022_ft.onnx` 有意不纳入版本管理，不要提交它。

### 已确定的事实
- 上下位机通过 USB CDC 虚拟串口通信。参考固件 `usb_task.c` 用的是 `CDC_Transmit_FS`/`CDC_Receive_FS`，代码里的 115200 波特率是名义值，**没有带宽瓶颈**。
- **下位机协议不改。** bridge、AutoAim、参考固件三方的 0xA5 都是 52 字节（含 dz2），字节布局一致。
- hardware_bridge 已有：
  - 0xA5/0xA6/0xA3 的编码，入口是 `BridgeCore::handle_vision_target` / `handle_rune_command` / `handle_robot_control`；
  - 收包回调 `set_packet_observer`，见 `bridge_core.hpp:60,73` 和节点 `hardware_bridge_node.cpp:200`；
  - 5 ms 定时器，见 `hardware_bridge_node.cpp:260`，`timer_callback` 在第 430 行。
- 下位机发来的包里没有时间戳。时间只能用 bridge 收到数据的时刻。
- AutoAim 的 0xA4/0xA3 只来自 DecisionBridge 插件（ROS 经 UDP 发过来）。导航侧的 0xA4 由 bridge 根据 `/control/chassis_cmd_vel` 发送；0xA3 由 bridge 根据 `/robot_control` 发送，这个话题由 `decision/bt/src/tovision_adapter.cpp` 发布。

### 任务 4.1：共享内存协议头文件
- 新建 `common/sentry_hardware_bridge/include/sentry_hardware_bridge/shm_protocol.hpp`：只依赖 C++ 标准库，不依赖 ROS。AutoAim 用同一份文件的拷贝，拷贝里注明来源路径和版本号。
- 两块区域，各只有一个写端：
  - `/sentry_b2v`：bridge 写，视觉读。
  - `/sentry_v2b`：视觉写，bridge 读。
- 每块的头部：`magic`、`version`、`total_size`、`writer_pid`、`heartbeat_mono_ns`（原子量，每个周期更新）、`epoch`（写端每次启动换一个新值）。
- b2v 的内容：
  - 姿态历史环，64 个样本。每个样本包含 rx_mono_ns、rx_real_ns、0x5A 的 roll/pitch/yaw、0x5E 的 small_yaw_abs/big_yaw_abs/small_yaw_rel、颜色和标志位。
  - 裁判数据快照（0x5B/0x5C/0x5D）。
- v2b 的内容：
  - `cmd_id`（每条新指令加 1）、`stamp_mono_ns`、`kind`（0 无、1 是 0xA5、2 是 0xA6）、byte1 位域、12 个 float。
  - 选中目标（字段照抄 AutoAim `src/app_plugin/include/bridge_protocol.hpp` 里的 SelectedTarget 载荷）。
- 读写同步用 seqlock：序号为奇数表示正在写；读方拷贝后序号有变化就重读。
- 用 `static_assert` 固定所有结构体的 `sizeof` 和关键偏移。
- 单测：单线程读写一致；人为把序号设成奇数时，读方会重试；环形下标越过 64 回绕正确；magic 或 version 不匹配时被拒绝。

### 任务 4.2：hardware_bridge 侧
- 新增 `src/shm_region.cpp/.hpp`，提供 `ShmWriter<T>` 和 `ShmReader<T>`：`shm_open`、`ftruncate`、`mmap`，权限 0660。bridge 启动时用 O_CREAT 创建并初始化两块区域，正常退出时 `shm_unlink`。不依赖 ROS。
- 收包：通过 `set_packet_observer` 注册回调。遇到 0x5A/0x5E 就写一条姿态样本，遇到 0x5B/0x5C/0x5D 就更新裁判快照。时间戳在回调里取。
- 发包：在 `timer_callback` 里 `core_->tick()` 之后读 v2b。满足以下条件才处理：
  - 视觉心跳在 50 ms 内；
  - `stamp_mono_ns` 在 100 ms 内；
  - `cmd_id` 是新的。
  满足时，kind=1 调 `handle_vision_target`，kind=2 调 `handle_rune_command`。超时就停止发送 0xA5，并只补发一次"不跟踪、不开火"的 0xA5；0xA6 不补发零值（否则云台会甩）。
- 选中目标：发布成 ROS 话题，给决策用。话题名和消息类型照搬决策现在读的那个，开工前在 `decision/` 里查清楚并写进报告。
- 新参数：`shm_enable`（默认 true）、`shm_b2v_name`、`shm_v2b_name`。原有的 ROS 订阅 `/tracker/target` 等保留不动。
- **底盘看门狗必须和视觉无关**：视觉数据不能刷新 0xA4 的看门狗时间。
- CMake 链接 `rt`。
- 测试：
  - 沿用现有的 PTY 测试方式（`test/test_hardware_bridge_pty.cpp`），新增一个用例：往 v2b 写一条指令，PTY 上收到正确的 0xA5。
  - 超时用例：100 ms 超时后发出"不跟踪、不开火"帧，之后不再发 0xA5。
  - 去重用例：同一个 `cmd_id` 不重复发送。
- 新增一个只启动 bridge 的启动文件，方便单独调视觉时使用。

### 任务 4.3：AutoAim 侧
- 新增 `src/app_plugin/receive_decoder/src/ShmReceiveDecoder.cpp/.hpp`：
  - 声明和 `RmReceiveDecoder` 相同的输出通道，沿用现有的映射函数。
  - 收到新样本才发布。bridge 心跳超过 50 ms 或 epoch 变了，就把数据标记为过期，并通知跟踪器清空状态。
- 新增 `src/app_plugin/send_encoder/src/ShmSendEncoder.cpp/.hpp`：
  - 不做串口 I/O，只把 0xA5/0xA6 和选中目标写入 v2b。
  - **不写 0xA4/0xA3。**
- 姿态插值工具：按图像时间戳（system_clock）在姿态环里找前后两个样本做插值，yaw 要处理 ±π 回绕。
  - 图像时间超出最新样本 10 ms 以内可以外推，超过就视为过期；早于最旧样本也视为过期。
  - 提供可调的时间偏移参数。
  - `RmTrackerManager` 改为按图像时间取插值后的姿态，修改点在 `RmTrackerManager.cpp:221` 附近。
- `config/runtime_config.json` 新增一套插件组合：`ShmReceiveDecoder` + `ShmSendEncoder`，不加载 DecisionBridge。原组合保留。
- `config/switches.json` 必须是 sentry 格式（bridge 只支持这一种）。
- 两个插件都用已有的 `REGISTER_PLUGIN` 机制注册。
- 测试：插值的单测（正常、回绕、越界）；双进程压力测试（写端每个字段都写同一个计数器，读端校验全部一致，持续 60 s，期间反复杀掉并重启两边）。

### 任务 4.4：实车验证（用户执行，审核方给出操作步骤）
1. 只开导航不开视觉：行为和以前完全一样，bridge 不发 0xA5。
2. 两边都开：共享内存里的 yaw 和 bridge 发布的 `/gimbal_state` 一致。
3. 在跟踪状态下杀掉视觉：100 ms 内 bridge 不再发 0xA5。
4. 杀掉 bridge：视觉在 50 ms 内判定过期，并清空跟踪状态。
5. 对比改动前后 `RmTrackerManager.cpp:311` 处"图像与姿态同步误差"日志的数值。

---

## 阶段 5：提速到 2 m/s

**前提**：阶段 0–3 在 0.5 m/s 下实车验证通过。
- 分级：0.5 → 1.0 → 1.5 → 2.0。每一级同步修改 MPC `max_velocity`、MINCO `max_vel` 和平滑器速度上限，契约测试必须通过。
- 每一级都录包，和上一级对比：跟踪误差、零速起步次数、重规划频率、指令方向跳变、到点用时。任何一项明显变差就停在这一级，报告审核方。
- 提速前检查：`trajectory_continuity_threshold`（0.4 m）在更高速度下是否频繁触发重置（看 `hook185.py` 输出），局部 costmap 5×5 m 的范围在更高速度下是否够用。只报告，不擅自改。

---

## 附：当前决策记录

| 日期 | 决策 |
|---|---|
| 2026-11-11 | 不整体替换为 rose_navigation，只借鉴思路；保留 Nav2 外壳（决策通过 NavigateToPose 发目标）。 |
| 2026-11-11 | 视觉与 bridge 通过共享内存连接，两个进程，bridge 独占串口；不走 UDP。设计速度上限 2 m/s。 |
| 2026-11-11 | 不延长 dog_map 障碍记忆。 |
| 2026-11-12 | 全局 costmap 不接先验地图。 |
| 2026-11-12 | "dog_map 进容器"按阶段 2 执行：先测组合模式，再改共享快照。 |
| 2026-11-12 | MINCO 零速重启的修复，在下一次实车录包中验证。 |
| 2026-11-12（后） | **用户要求一次性实现阶段 1–4 全部代码**，不等逐阶段实车验证；效果不好就整体回退。回退点：`~/nav_plan_patches/rollback_2026-11-12/`（HEAD 959e83b + `sentry_uncommitted.patch`，git ref `refs/backup/pre-refactor-2026-11-12`；AutoAim HEAD 46a7b4b）。因此：任务 1.3 加速度直接取 2.0（不再询问）；新功能默认开启，但每项都必须有关闭开关；阶段 2.1 的"先试组合模式"并入实车验证；阶段 5 不做（速度上限保持 0.5）。 |
| 2026-11-12（晚） | AutoAim 直接拷贝进 `vision/autoaim`（不带历史，`COLCON_IGNORE`，自带 cmake 编译）；共享内存协议头只保留 bridge 那一份；旧 ROS 视觉全删，接口包挪到 `common/`；`vision_standalone` 模式和 `vision_source` 参数取消。本文阶段 4 中 `/home/ben/VSG/AutoAim_Thunder_826` 的路径现在对应 `vision/autoaim`。 |
