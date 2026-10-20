# Sentry27 硬件适配:实车落地 + 仿真

> 本仓库是我的 **27 号哨兵硬件适配工作树**(分支
> `feat/hardware-adaptation-dual-lio`),建立在 HERO 2026 赛季哨兵导航
> 开源代码(decision / perception / planning 算法栈)之上。
> 核心工作:把开源导航链接入实车(MCU 串口协议 + Livox MID360 + 双 LIO
> 定位 + 冷启动重定位),并在**无硬件可验证**的前提下,用契约、冻结证据
> 和 fail-closed 设计保证"接上真车就能用、且用错也安全"。

---

## 1. 技术框架(全栈)

### 1.1 系统底座

- **ROS 2 Jazzy**(Ubuntu 24.04),colcon 工作区,多包结构(task 12 起按
  域分目录:vision / navigation / decision / common)。
- 自定义接口消息:`interfaces`(MincoTrajectory 多项式轨迹、
  NavOutput 导航输出、TrackerOutput 等)、`serial_interfaces`
  (Refree/Radar/Tojudge 等裁判系统消息)。
- 语言与数值底座:C++20/C++17,`Eigen3`、`PCL`、`TBB`、`OpenMP`,
  日志用 `glog`(Super-LIO)/`spdlog`(shinji)。

### 1.2 感知与定位(perception)

- **Super-LIO** — 主后端(GPLv3,ECUST)
  - **18 维状态迭代 ESKF**(3 次迭代)+ 平面特征概率残差;
  - **哈希增量体素地图 OctVoxMap**(robin-hood 哈希 + 固定 K 近邻堆,
    非 ikd-Tree)+ TBB 并行;
  - 内置重定位 = PCL NDT + ICP 级联。

- **Small Point-LIO** — 副后端(MIT)
  - Point-LIO 家族:**30 维连续时间误差状态 KF**(含 IMU 动力学状态)+
    带点时间戳的批处理更新;
  - **iVox/SmallOctVox 增量体素地图**(ankerl::unordered_dense);
  - 纯 Eigen+TBB,**零 PCL 依赖**。

- **shinji** — 全局重定位(GPL-3.0)
  - **TEASER++**(GNC-TLS + FPFH 特征,零初值)粗配准 →
    **small_gicp**(GICPFactor)精配准;
  - 时间体素过滤剔除动态物体;PCL CropBox;spdlog。

- **small_gicp_relocalization** — 第一梯队重定位(Apache-2.0)
  - **koide3 small_gicp 库**(vendored @8a2d373):GICP + OpenMP 并行
    约减、协方差 KdTree、地面约束自由度掩码;
  - **三重接受门槛 + 防跳变限制**。

双后端输出同一套归一契约(`/localization/odometry` +
`/localization/cloud_registered` + 动态 `map→base_link` TF),启动时二选一。

### 1.3 导航与规划(planning)

- **dog_map** — 自定义**对数几率占用栅格**(多图层 cv::Mat + TBB),
  发布 ROG-Map 风格 `/rog_map/*` 话题。
- **fast_layer** — Nav2 代价地图插件(`nav2_costmap_2d::CostmapLayer`),
  消费点云标记障碍。
- **hero_mpc_controller** — **ACADOS MPC**(libacados/hpipm/blasfeo +
  生成 C 代码):**6 状态全向模型,N=40 / 2s 预测时域**,QP 部分紧缩
  HPIPM + GAUSS-NEWTON + ERK 积分 + SQP-RTI;直接跟踪 MINCO 多项式轨迹。
- **pb_minco_smoother** — **GCOPTER MINCO 轨迹优化器**(vendored,含
  L-BFGS、SDLP):两阶段优化,ESDF 障碍代价从代价地图裁剪计算。
- **pb_nav2_plugins** — 扩展插件:BackUpFreeSpace 行为(退避到自由
  空间)、IntensityVoxelLayer 代价图层、IsStuck 行为树条件节点。
- **hero2025_nav_bringup** — Nav2 完整装配:controller / planner /
  smoother / behavior / bt_navigator / velocity_smoother 六个 server;
  SmacPlannerHybrid 全局规划 + MPC 局部控制。

### 1.4 决策层(decision)

- **BehaviorTree.CPP 4.6.2**(仓库内 vendored,含 ZeroMQ/SQLite 依赖)。
- `bt` 包注册自定义行为树节点:能量机关状态机 `RuneStateMachine`、
  追击 `Nav`(包装 nav2 NavigateToPose)、`GuardWithAttack`、
  `CheckValue`/`DoubleCheckValue`(阈值触发/退出 = 优先级打断)、
  自动瞄准管理、护甲血量监控等;XML 行为树 10 Hz 运行时 tick,
  裁判系统数据经黑板上抛。

### 1.5 实车硬件接口(interfaces)

- **sentry_hardware_bridge**:**9 种冻结 MCU 串口包**;**CRC16**(反射多项式
  0x8408,CRC-16/ARC 族,低字节先发)独立实现;串口 = POSIX termios
  8N1 115200、`flock` 独占 + by-id 稳定设备校验;看门狗超时写一次零帧
  后永久停止;AF_UNIX 抽象 socket 单实例锁。协议正确性由**四层独立
  证据锁定**(实机源 SHA → ABI 探针 → 独立 CRC 比对 → golden fixture),
  **线上字节与实机逐位一致**。

### 1.6 仿真(simulation)

- **Gazebo Sim 8 (Harmonic)**:gz-plugin2 / gz-transport13 / gz-msgs10 /
  sdformat14;物理引擎强制 `gz-physics-dartsim-plugin`(场地 SDF 用 dart
  物理 + Bullet 碰撞检测),渲染 ogre2。
- **LivoxRaycastSystem**:gz-sim8 `RaycastData` ECS 组件驱动——PreUpdate
  写射线、Physics 回填交点、PostUpdate 发布;**10 Hz、SensorDataQoS**,
  输出 `livox_ros_driver2` CustomMsg 契约 + 辅助 PointCloud2。
- **HolonomicPoseSystem**:订阅 gz.msgs.Twist 驱动底盘
  (SetWorldPoseCmd 运动学控制,无关节)。
- **ros_gz_bridge / ros_gz_sim**:`/clock`、`/livox/imu`、
  `/cmd_vel_chassis` 双向桥接与机器人 spawn。

### 1.7 验证与工具链(scripts)

- **契约验证**:PyYAML 契约文件 + **SHA-256 摘要钉死**
  (runtime_contract_validation.py);导入包逐文件 SHA-256 清单
  (validate_*_imports.py,钉死上游 commit)。
- **MCU 协议验证**:golden frame + CRC-16 逐字节比对
  (validate_mcu_protocol.py,uv 脚本)。
- **运行时冒烟门禁**:七个 smoke 脚本通过 ROS 2 CLI 探活
  (`ros2 node/topic/service list` + QoS 校验)验证真实图与契约一致。
- **回放验收**:`rosbag2_py`(mcap/sqlite3)离线分析录制包 +
  rclpy 反序列化,JSON 用 `python3 -m json.tool` 校验(无 jq)。
- 注:所谓"变异测试"实为**篡改/突变拒绝测试**(修改钉死摘要或契约后
  必须被拒绝),非经典 mutation testing。

---

## 2. 我的修改与设计(核心)

### 2.1 实车 MCU 串口协议:冻结契约 + 安全桥接

- `mcu_protocol.yaml` **冻结 9 种实车串口包**(头/长度/字段偏移/位序/CRC),
  正确性由**四层独立证据锁定**(实机源 SHA → ABI 探针 → 独立 CRC 比对 →
  golden fixture),**线上字节与实机逐位一致**。
- `sentry_hardware_bridge` 三层结构:纯 codec 库(无 ROS/串口依赖)、
  transport 层(严格 profile 解析 + by-id 稳定设备 + 独占串口)、ROS 节点
  (**唯一订阅者 + 唯一 MCU 写者**)。

### 2.2 双 LIO 后端归一化(二选一)

- **Super-LIO**:实机字节级导入 + 归一适配。
- **Small Point LIO**:最小提取 + 归一适配。
- 两者输出**同一套归一契约**;每个导入包有 `SOURCE.md`(出处/许可/改动
  范围)+ `import_manifest.json`(**逐文件 SHA-256**,portable + live
  双源核验,CRLF 字节保真)。

### 2.3 两级冷启动重定位 + 梯度升级

- **第一梯队 small_gicp**(实车同款):需初值,**三重接受门槛 + 防跳变
  限制**,被拒保持上次结果。
- **第二梯队 shinji**:TEASER++ 全局特征匹配,**零初值**。
- **auto 梯度升级**:监督节点统计连续拒绝,**冷却期内把最新全局解作为
  种子喂回第一梯队;过期结果绝不升级**;auto 下 shinji 不发 TF。
- 启动时 `relocalization:=none|small_gicp|shinji|auto` 一键选择。

### 2.4 契约驱动的六模式系统 + fail-closed 全链路

- `config/contracts/*.yaml` 数据化描述每个模式的节点允许集、话题所有权、
  串口策略、运动策略;**七个运行时冒烟门禁 + 契约校验器**验证真实 ROS 图
  与契约一致。
- 默认 `disabled` 模式零节点零动作——**安全是默认值,不是选项**。
- **profile 门禁**:实车事实未填齐则 `hardware_smoke` 在开串口前拒绝。
- **看门狗零帧**:启动先写精确零帧,故障后**永久停止、无重连**。
- **stale-zero**:任一参考过期/非法只发精确正零。

### 2.5 帧语义显式分离 + 唯一所有权

- `fake_vel_transform` 把 **`odometry_frame`(里程计帧)与 `map_frame`
  (地图帧)分开参数化**,跨帧 yaw 相减语义与实车 legacy 行为一致。
- **每话题恰好一个发布者/一个订阅者**;AF_UNIX socket 单实例锁 +
  串口独占 flock + by-id 校验,禁止任何绕过路径。

### 2.6 Gazebo Sim 8 仿真(无硬件运行整条导航链)

- `common/` 移植并适配了 **Gazebo Sim 8 (Harmonic)** 仿真:
  `gz_livox_simulation`(Livox CustomMsg 点云 + IMU + 全向底盘)+
  `pb_rm_simulation`(RMUC2024/2026、RMUL2024 场地)。
- 场地 mesh 降面优化(**36 万 → 1.5 万面**),**RTF 达到 1.0 实时**;
  仿真传感器帧与实车 URDF 对齐,后端 extrinsic 直接复用。
- 导航模式下 **RMUC 先验图参与 dog_map**:启动时按 `world` 参数查表加载
  `maps/<world>.yaml` 先验栅格(rmuc* → RMUC.yaml;RMUL 无先验图,
  dog_map 改用 44×34 m 的实时栅格,范围由 `fallback_origin_x/y`、
  `fallback_size_x/y` 配置)。live 链已修复:dog_map 单输入
  订阅 `/localization/cloud_registered`(LIO 配准点云),发布
  `/rog_map/*` 供 fast_layer 消费,与实车 `nav2:=true` 组装共用同一条链。
- `sim_launch.py` 是独立入口,不触碰六模式契约;`run_sim.sh` 一键启动。

仿真重启时请保持 launch 在前台运行并使用 `Ctrl+C` 退出；重新启动前执行
`./scripts/kill_sim.sh`。脚本先优雅停止 launch、Gazebo、LIO 和 Nav2，再清理
无响应残留进程，避免半退出节点在下一轮启动时复活导致界面闪退或速度指令串线。

### 2.7 无硬件可验证性

- **PTY 台架**:真串口语义(帧字节、看门狗时序、独占锁)无需实车。
- **合成地图/点云**:重定位节点图级验证。
- **篡改/突变拒绝测试**:每个拒绝路径都有反向注入测试。
- **七冒烟 + 契约/矩阵门禁 + 全量套件**:任何提交前一键复跑(STARTUP.md 第 4 节)。

---

## 3. 工作树结构

仓库根目录即统一 colcon 工作区（build/ install/ log/ 生成在根目录；
启动/构建命令见 STARTUP.md）。

```
vision/                       自瞄域(原 rm_vision_ws/src 六包,task 12 归入)
  rm_auto_aim/                自瞄检测/跟踪/打符算法包
  rm_decision_interfaces/     自瞄侧裁判系统消息
  rm_gimbal_description/      云台/相机 URDF
  rm_serial_driver/           自瞄独立模式串口驱动
  rm_vision_bringup/          自瞄独立模式 bringup
  ros2_hik_camera/            HIK 相机驱动(package: hik_camera)
navigation/                   导航域(原 perception/ + planning/ 合并,task 12 归入)
  super_lio/                   Super-LIO 后端(字节级导入 + 归一适配)(我的)
  small_point_lio/             Small Point LIO 后端(最小提取 + 归一适配)(我的)
  global_localization/shinji/  第二梯队全局重定位(TEASER++ + GICP)(我的)
  relocalization/
    small_gicp_relocalization/ 第一梯队重定位(实车同款)(我的)
    relocalization_supervisor/ 梯度升级监督节点(我的)
  nav_cv_bridge/               视觉目标桥接(上游原样)
  lidar_merge/ hero_lidar_scan/ 历史双雷达节点(上游原样,matrix 记录为 deferred,
                               目录内有 COLCON_IGNORE,不参与统一构建)
  fake_vel_transform/          唯一底盘命令发布者(速度变换 + stale-zero)(我的)
  hero2025_nav_bringup/        归一契约 + 六模式组装 + 导航配置 + URDF(我的)
  sentry_bench_nodes/          合成回放源 / 测试命令源(我的)
  dog_map/ hero_mpc_controller/ pb_minco_smoother/ pb_nav2_plugins/
                               HERO 原有导航算法(上游原样,仅接线)
  zenoh_bridge.json5           zenoh 桥接配置(随 perception/ 迁入)
decision/                     决策域
  bt/                          行为树自定义节点(我的接线)
  BehaviorTree.CPP/            行为树库 4.6.2(vendored)
common/                       共享域(原 interfaces/ + simulation/ 合并,task 12 归入)
  sentry_hardware_bridge/      实车 MCU 协议:契约、codec、安全桥接节点(我的)
  serial_interfaces/           HERO 原有裁判/雷达消息(上游原样)
  interfaces/                  HERO 原有规划消息(上游原样)
  gz_livox_simulation/         Gazebo Sim 8 仿真核心(Livox 点云 + IMU + 底盘)
  pb_rm_simulation/            RoboMaster 场地(RMUC2024/2026、RMUL2024)
  livox_laser_simulation_RO2/  mid360 扫描模式资产(package: ros2_livox_simulation)
  livox_ros_driver2/           源码安装的 Livox 驱动(CustomMsg 类型)
  ign_sim_pointcloud_tool/     辅助点云转换
scripts/
  验证器/冒烟门禁/审计(详见 STARTUP.md 第 4 节)
docs/
  hardware/                    协议字段映射、实车源码哈希清单
  deployment/                  启动流程、回退、冷启动操作
package_matrix.yaml            41 包分类矩阵(38 required / 3 deferred)
```

（vision 各包此前位于 `rm_vision_ws/src/`、其余内容此前位于
`Sentry27_809_hardware_adaptation/`；task 3 整体平移到仓库根，task 12 按
用户指定的领域结构归入 vision/ navigation/ decision/ common/ 四个域目录
——历史出处仅作溯源记录。）

---

## 4. 数据流与所有权

```
传感器 → 后端(二选一, world=map 或 odom)
           ├─ /localization/odometry        （唯一发布者）
           ├─ /localization/cloud_registered（唯一发布者）
           └─ 动态 TF map→base 或 odom→base （唯一发布者）

重定位(可选) → map→odom TF(唯一发布者,仅 relocalization≠none)

Nav2/MINCO/MPC → /control/nav_cmd_vel → fake_vel_transform
                → /control/chassis_cmd_vel(唯一发布者)
                → hardware_bridge(唯一订阅者+唯一 MCU 写者)
                → 串口(by-id 稳定设备,独占锁)
```

"**唯一**"是强制契约(`config/contracts/*.yaml` + 运行时图门禁),
**不是约定**——每话题恰好一个发布者/订阅者,禁止任何绕过路径。

---

## 5. 启动方式

所有启动命令见 **`STARTUP.md`**(环境准备、统一顶层启动、六模式矩阵、
参数速查、一键验证)。核心入口:

```bash
# 统一顶层（三档）：integrated | vision_standalone | sim；默认零节点安全态
ros2 launch hero2025_nav_bringup sentry_bringup.launch.py mode:=integrated

ros2 launch hero2025_nav_bringup modes_launch.py                # 安全默认(空)
ros2 launch hero2025_nav_bringup modes_launch.py mode:=super_lio # 定位
ros2 launch hero2025_nav_bringup modes_launch.py mode:=replay    # 合成回放
./scripts/run_sim.sh                                             # 仿真
```

---

## 6. 当前边界(诚实声明)

- **⚠ 实车冒烟 BLOCKED**:七项实车事实缺一不可——固件版本、by-id 设备
  序列号、data_bits、看门狗实测、时间同步状态、相机序列号+动态外参、
  以及由它们背书的 `configured:true`(完整清单见
  `docs/deployment/sentry27-bringup.md`)。task-10 失败矩阵逐字段验证:
  缺任何一项、或仅翻转 `configured`,profile 验证都按缺失字段逐条点名
  拒绝(fail-closed)。
- **重定位收敛质量未验证**:TEASER++/GICP 在场地的实际精度需现场
  先验地图与真扫描。
- **实车 nav2 组装具备、默认关闭**:`nav2:=false` 为默认(fail-closed
  哲学,与串口/profile 门禁一致)。`nav2:=true` 时组装完整 nav2
  (navigation_launch + 条件 map_server + dog_map),已通过 dry-run
  展开与契约测试验证,**未实车验证**;手动核验清单见
  `docs/deployment/nav_field_test_guide.md`。
- **雷达驱动默认关闭**:`lidar_driver:=false` 为默认。`lidar_driver:=true`
  仅在 hardware_smoke 模式启动 livox_ros_driver2 并 remap
  `/livox/lidar/pointcloud→/sensors/lidar`、`/livox/imu→/sensors/imu`;
  同样只完成组装与 remap 验证,**未接真雷达验证**。
- **shinji centered 粗对齐数学疑点(latent)**:coarse_align 的 centered
  分支疑点未修复;hero 配置 `centered:false` 未激活该路径,导入纪律下
  保持原样,激活前需数学审计。
- **`/tracker/target` 在 integrated 模式无生产者**(已知开放项):
  target_adapter 的上游视觉目标话题在 integrated 组装里没有生产者,
  归属 vision bringup 任务,**不在导航修复计划范围内**(未实现、只登记)。
- **super_lio PointCloud2 路径逐点时间字段风险**:实车契约路径
  `/sensors/lidar`(PointCloud2)由 VELO16 解析分支(lidar_type=3)读取
  velodyne `time` 字段,而 livox PointCloud2 原生提供的是 `timestamp`
  (double)——`end_time==start_time` 守卫可能吞掉逐点去畸变。已知风险
  记录在 `super_lio/config/hero_normalized.yaml` D1 注释,无法无硬件
  验证,**实车手动核验清单**在 `docs/deployment/nav_field_test_guide.md`。
- **历史遗留**:`lidar_merge`/`hero_lidar_scan` 为双雷达时代节点,
  已记录为 inactive(dog_map 已改订阅 `/localization/cloud_registered`,
  `/livox/cloud_scans` 链无消费者),激活前需重新审计。

---

## 7. 上游基础(HERO 2026 开源)

本工作树的导航算法栈来自 **HERO 2026 赛季哨兵导航开源项目**
(哈尔滨工业大学(威海)HERO 竞技机器人实验室 25,26 赛季导航组:
刘谨搏、赵家康、冯永康)。原项目的决策层、感知层前端、双机通信
(zenoh + PTP 硬同步)、后端(dog_map/fast_layer 代价地图)、MPC + MINCO
轨迹优化、导航回退插件与标定工具等模块,在本工作树中**作为算法底座
原样保留并接线,算法本身未改动**。模块细节见上游开源仓库
(https://github.com/LiuJinbo1027/HERO_2026_Sentry_NAV)。

---

## 8. 参考与致谢

1. 哈尔滨工业大学(威海)HERO 战队 2025、2026 赛季全体队员
2. 陈立憨 — 深圳北理莫斯科大学
3. 张昊鹏 — 中国科学技术大学
4. 浙江大学 — GCOPTER、DDR-Opt
5. 喻衡 — 北京理工大学
6. 香港大学 SUPER 团队 — ROG-Map + 局部 MINCO 优化思路
7. Super-LIO(华东理工大学)/ Point-LIO(香港大学)/ TEASER++(MIT-SPARK)
   / small_gicp(Kenji Koide)/ GCOPTER / ACADOS / BehaviorTree.CPP

---

> 为 RoboMaster 的技术进步留下些什么,才不枉疯狂过一场。
