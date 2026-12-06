# Sentry27 启动手册

> 所有命令均为**完整可复制版**（已包含目录切换、环境加载与 `ACADOS_SOURCE_DIR`），打开新终端直接粘贴即可运行。
> 默认工作区路径：`~/Sentry_thunder_817`；先验地图软链：`~/maps/current`。

---

## 1. 正式比赛整机启动（先验地图 + 导航 + 比赛决策 + 自瞄）

> **只需 2 个终端**：`modes_launch.py` 传入 `decision:=true` 后会自动拉起行为树，**不要**再另开终端运行 `decision_launch.py`（会节点冲突）。
> **赛前 3 项必查**：
> 1. `ls -l ~/maps/current` 指向本场地的地图目录（内含 `prior.pcd` 和 `bundle/`）；
> 2. `decision/bt/config/xml/RMUL_26_11_13.xml` 内的攻击点/补给点坐标已按本场地图更新；
> 3. `vision/autoaim/config/switches.json` 中 `estimator_record.enable` 为 `0`（比赛不录包省盘）。

### 终端 1：硬件桥 + 雷达 + 定位重定位 + Nav2 + 比赛决策

```bash
cd ~/Sentry_thunder_817
source /opt/ros/jazzy/setup.bash && source install/setup.bash
export ACADOS_SOURCE_DIR=$HOME/acados

ros2 launch hero2025_nav_bringup modes_launch.py \
  mode:=hardware_smoke \
  profile_path:=$HOME/Sentry_thunder_817/navigation/hero2025_nav_bringup/config/robot_profiles/sentry27_onsite.yaml \
  relocalization:=small_gicp \
  prior_map:=$HOME/maps/current/prior.pcd \
  map_bundle:=$HOME/maps/current/bundle \
  lidar_driver:=true \
  nav2:=true \
  vision_targets:=true \
  decision:=true \
  decision_xml:=$HOME/Sentry_thunder_817/decision/bt/config/xml/RMUL_26_11_13.xml \
  use_map_server:=false use_static_layer:=false \
  chassis_linear_gain:=1.0 chassis_axis_rotation_deg:=0.0
```

### 终端 2：自瞄（AutoAim，等终端 1 起来后再启动）

```bash
cd ~/Sentry_thunder_817/vision/autoaim
./scripts/run_once.sh
```

---

## 2. 场地练车 / 无先验地图巡逻（自建图 + 巡逻小陀螺 + 自瞄）

适合**没有裁判系统比赛信号**或**临时场地没有先验地图**时的联调测试。默认行为树为 `PatrolSpin.xml`（上电即巡逻小陀螺，无需裁判系统 `competition_stage==4`）。

### 终端 1：导航 + 自建图 + 巡逻决策

```bash
cd ~/Sentry_thunder_817
source /opt/ros/jazzy/setup.bash && source install/setup.bash
export ACADOS_SOURCE_DIR=$HOME/acados

ros2 launch hero2025_nav_bringup modes_launch.py \
  mode:=hardware_smoke \
  profile_path:=$HOME/Sentry_thunder_817/navigation/hero2025_nav_bringup/config/robot_profiles/sentry27_onsite.yaml \
  relocalization:=small_gicp self_map:=true \
  lidar_driver:=true \
  nav2:=true \
  vision_targets:=true \
  decision:=true \
  decision_xml:=$HOME/Sentry_thunder_817/decision/bt/config/xml/PatrolSpin.xml \
  use_map_server:=false use_static_layer:=false \
  chassis_linear_gain:=1.0 chassis_axis_rotation_deg:=0.0
```

### 终端 2：自瞄（需要追击/打靶时启动）

```bash
cd ~/Sentry_thunder_817/vision/autoaim
./scripts/run_once.sh
```

### 变体：只跑导航（在 RViz 里手动点 2D Goal Pose，不跑行为树）

```bash
cd ~/Sentry_thunder_817
source /opt/ros/jazzy/setup.bash && source install/setup.bash
export ACADOS_SOURCE_DIR=$HOME/acados

ros2 launch hero2025_nav_bringup modes_launch.py \
  mode:=hardware_smoke \
  profile_path:=$HOME/Sentry_thunder_817/navigation/hero2025_nav_bringup/config/robot_profiles/sentry27_onsite.yaml \
  relocalization:=small_gicp self_map:=true \
  lidar_driver:=true \
  nav2:=true \
  use_map_server:=false use_static_layer:=false \
  chassis_linear_gain:=1.0 chassis_axis_rotation_deg:=0.0
```

> 若想**热改 XML 并单独重启行为树**（不重启导航），可在上面 `decision:=false` 的基础上另开终端运行：
> ```bash
> cd ~/Sentry_thunder_817
> source /opt/ros/jazzy/setup.bash && source install/setup.bash
> ros2 launch bt decision_launch.py \
>   xml_config_path:=$HOME/Sentry_thunder_817/decision/bt/config/xml/PatrolSpin.xml
> ```

---

## 3. 赛前适应性训练：现场建图 → 保存地图 → 采路点

### 3.1 启动建图跑图（必须带 `save_pcd:=true`）

```bash
cd ~/Sentry_thunder_817
source /opt/ros/jazzy/setup.bash && source install/setup.bash
export ACADOS_SOURCE_DIR=$HOME/acados

ros2 launch hero2025_nav_bringup modes_launch.py \
  mode:=hardware_smoke \
  profile_path:=$HOME/Sentry_thunder_817/navigation/hero2025_nav_bringup/config/robot_profiles/sentry27_onsite.yaml \
  relocalization:=small_gicp self_map:=true save_pcd:=true \
  lidar_driver:=true \
  nav2:=true use_map_server:=false use_static_layer:=false
```

### 3.2 跑完一圈后保存、调平并设为当前地图（另开终端）

```bash
source /opt/ros/jazzy/setup.bash && source ~/Sentry_thunder_817/install/setup.bash
export LD_LIBRARY_PATH=$(echo "$LD_LIBRARY_PATH" | tr ':' '\n' | grep -v '^/opt/MVS' | paste -sd:)

MAP_DIR=$HOME/maps/field_$(date +%H%M)
ros2 run small_gicp_relocalization onsite_map --output "$MAP_DIR" --start-pose 0 0 0
ln -sfn "$MAP_DIR" "$HOME/maps/current"
ls -la "$HOME/maps/current"
```

### 3.3 离线在 RViz 里点选行为树路点（不需要开雷达和导航）

```bash
# 终端 A：发布先验地图点云并监听点击（在 RViz 用 "Publish Point" 工具点击空旷地面）
cd ~/Sentry_thunder_817
source /opt/ros/jazzy/setup.bash && source install/setup.bash
python3 scripts/pick_waypoints.py --map ~/maps/current/prior.pcd
```

```bash
# 终端 B：打开选点专用 RViz
cd ~/Sentry_thunder_817
source /opt/ros/jazzy/setup.bash && source install/setup.bash
rviz2 -d scripts/pick_waypoints.rviz
```

---

## 4. 单独调试自瞄（只起硬件桥，不起导航）

### 终端 1：硬件桥（创建 `/sentry_b2v`、`/sentry_v2b` 共享内存）

```bash
cd ~/Sentry_thunder_817
source /opt/ros/jazzy/setup.bash && source install/setup.bash

ros2 launch sentry_hardware_bridge bridge_only.launch.py \
  profile_path:=$HOME/Sentry_thunder_817/navigation/hero2025_nav_bringup/config/robot_profiles/sentry27_onsite.yaml \
  shm_publish_selected_target_topic:=/tracker/target
```

### 终端 2：启动自瞄

```bash
cd ~/Sentry_thunder_817/vision/autoaim
./scripts/run_once.sh
```

### 自瞄可视化与追踪录包分析

- **Foxglove 实时看曲线/图像**：连接 `ws://<车载机IP>:8765`，可导入布局 `vision/autoaim/config/foxglove_dual_camera_layout.json`。
- **开启/关闭追踪器 MCAP 录包**（重启自瞄生效，数据写到 `vision/autoaim/logs/estimator/session_*/`）：

```bash
# 开启录包
sed -i 's/"estimator_record": { "enable": 0 }/"estimator_record": { "enable": 1 }/' ~/Sentry_thunder_817/vision/autoaim/config/switches.json

# 录完务必关闭
sed -i 's/"estimator_record": { "enable": 1 }/"estimator_record": { "enable": 0 }/' ~/Sentry_thunder_817/vision/autoaim/config/switches.json
```

```bash
# 离线分析最新一次录制的 MCAP（加 --plot /tmp/report.png 可导出诊断图）
python3 ~/Sentry_thunder_817/scripts/analyze_estimator_mcap.py
```

---

## 5. 可视化与导航录包（随时可开）

### RViz 可视化

```bash
cd ~/Sentry_thunder_817
source /opt/ros/jazzy/setup.bash && source install/setup.bash
ros2 launch hero2025_nav_bringup rviz_launch.py
```

### 导航录包与离线报告

> 统一保存到 `~/bags/`，用脚本录制不要手写 `ros2 bag record`（Ctrl-C 退出，异常中断也会自动补建 `metadata.yaml`）。

```bash
# 完整录包（含 /sensors/lidar、/sensors/imu，可离线重放 LIO）
~/Sentry_thunder_817/scripts/record_nav_bag.sh match

# 精简录包（不录原始雷达和 IMU，体积小很多，适合只看轨迹/决策）
RAW=0 ~/Sentry_thunder_817/scripts/record_nav_bag.sh avoid

# 生成单文件 HTML 诊断报告（轨迹、速度、定位状态、重定位事件）
python3 ~/Sentry_thunder_817/scripts/nav_report.py ~/bags/<bag目录>
```

---

## 6. 仿真调试（Gazebo Sim，零物理串口）

> 每次启动前先执行 `./scripts/kill_sim.sh` 清理后台残留；退出仿真请在前台终端按 `Ctrl-C`。

```bash
# 仿真导航模式（nav2 + dog_map + MPC/MINCO，默认 rmuc_2026 场地）
cd ~/Sentry_thunder_817
source /opt/ros/jazzy/setup.bash && source install/setup.bash
export ACADOS_SOURCE_DIR=$HOME/acados
./scripts/kill_sim.sh
ros2 launch hero2025_nav_bringup sim_launch.py mode:=navigation rviz:=true
```

```bash
# 仿真建图模式（自动绕圈跑图）
cd ~/Sentry_thunder_817
source /opt/ros/jazzy/setup.bash && source install/setup.bash
export ACADOS_SOURCE_DIR=$HOME/acados
./scripts/kill_sim.sh
ros2 launch hero2025_nav_bringup sim_launch.py
```

- 常用可选参数：`world:=rmuc_2026|rmuc_2027|rmuc_2024|rmul_2027|rmul_2024`、`headless:=true`、`backend:=super_lio`、`relocalization:=small_gicp self_map:=true`。
- LIO 内置 10 s 延迟启动属正常设计；若出现 `Robot is out of bounds` 说明 LIO 发散，`Ctrl-C` 后执行 `./scripts/kill_sim.sh` 重启即可。

---

## 7. 编译、参数速查与验证

### 7.1 编译工作区（改代码后）

```bash
# 1) ROS2 导航 / 决策 / 硬件桥（未装 Gazebo 的实车可追加 --packages-skip gz_livox_simulation）
cd ~/Sentry_thunder_817
source /opt/ros/jazzy/setup.bash
colcon build --symlink-install \
  --allow-overriding behaviortree_cpp \
  --cmake-args -DACADOS_INSTALL_DIR=$HOME/acados

# 2) 自瞄（纯 CMake，不参与 colcon）
cd ~/Sentry_thunder_817
cmake -S vision/autoaim -B vision/autoaim/build -DCMAKE_BUILD_TYPE=Release
cmake --build vision/autoaim/build --parallel 8
```

### 7.2 `modes_launch.py` 常用参数速查

| 参数 | 常用值 | 默认 | 说明 |
|---|---|---|---|
| `mode` | `hardware_smoke` / `bench_loopback` / `small_point_lio` / `super_lio` / `replay` / `disabled` | `disabled` | 实车一律用 `hardware_smoke` |
| `profile_path` | `.../sentry27_onsite.yaml` | 空 | 实车硬件配置档案 |
| `relocalization` | `small_gicp` / `none` | `none` | 实车用 `small_gicp` |
| `prior_map` / `map_bundle` | `~/maps/current/prior.pcd` / `.../bundle` | 空 | 比赛先验地图与重定位包（与 `self_map:=true` 互斥） |
| `self_map` | `true` / `false` | `false` | 无先验地图模式 |
| `save_pcd` | `true` / `false` | `false` | 仅现场建图跑图时开，保留整图供 `onsite_map` 保存 |
| `lidar_driver` | `true` / `false` | `false` | 启动 Livox 雷达驱动 |
| `nav2` | `true` / `false` | `false` | 启动 Nav2 + dog_map + MPC/MINCO |
| `vision_targets` | `true` / `false` | `false` | 启动 `target_adapter` 接入 `/tracker/target` |
| `decision` | `true` / `false` | `false` | 启动决策行为树层（开启后勿再单独起 `decision_launch.py`） |
| `decision_xml` | `.../RMUL_26_11_13.xml` / `.../PatrolSpin.xml` | `PatrolSpin.xml` | 比赛用 `RMUL_26_11_13.xml`，练车用 `PatrolSpin.xml` |
| `use_map_server` / `use_static_layer` | `false` | `true` | 当前实车用 dog_map 实时栅格，统一设 `false` |

### 7.3 改代码后的常用自检

```bash
# 自瞄核心单测
ctest --test-dir ~/Sentry_thunder_817/vision/autoaim/build -R "tracker|ekf|ukf|integration" --output-on-failure

# 导航/桥契约与单元测试
cd ~/Sentry_thunder_817
source /opt/ros/jazzy/setup.bash && source install/setup.bash
python3 scripts/runtime_contract_validation.py
python3 scripts/validate_runtime_contracts.py navigation/hero2025_nav_bringup/config/contracts
colcon test --packages-select sentry_hardware_bridge
colcon test --packages-select target_adapter
colcon test --packages-select bt
```
