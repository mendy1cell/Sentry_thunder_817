# Sentry27 启动手册

本手册覆盖归一化集成后的全部启动方式。仓库根目录即统一 colcon 工作区，
所有命令都从 `/home/ben/VSG/Sentry_thunder_817` 目录执行。

、
导航加自瞄准
cd ~/Sentry_thunder_817
source /opt/ros/jazzy/setup.bash && source install/setup.bash
export ACADOS_SOURCE_DIR=$HOME/acados

ros2 launch hero2025_nav_bringup modes_launch.py \
  mode:=hardware_smoke \
  profile_path:=$HOME/Sentry_thunder_817/navigation/hero2025_nav_bringup/config/robot_profiles/sentry27_onsite.yaml \
  relocalization:=small_gicp self_map:=true \
  lidar_driver:=true \
  nav2:=true decision:=true vision_targets:=true use_map_server:=false use_static_layer:=false \
  chassis_linear_gain:=1.0 chassis_axis_rotation_deg:=0.0


cd ~/Sentry_thunder_817
source /opt/ros/jazzy/setup.bash && source install/setup.bash
export ACADOS_SOURCE_DIR=$HOME/acados

ros2 launch hero2025_nav_bringup modes_launch.py \
  mode:=hardware_smoke \
  profile_path:=$HOME/Sentry_thunder_817/navigation/hero2025_nav_bringup/config/robot_profiles/sentry27_onsite.yaml \
  relocalization:=small_gicp self_map:=true \
  lidar_driver:=true \
  nav2:=true decision:=true vision_targets:=true use_map_server:=false use_static_layer:=false \
  chassis_linear_gain:=1.0 chassis_axis_rotation_deg:=0.0


cd ~/Sentry_thunder_817
source /opt/ros/jazzy/setup.bash && source install/setup.bash

ros2 launch bt decision_launch.py \
  xml_config_path:=$HOME/Sentry_thunder_817/decision/bt/config/xml/PatrolSpin.xml



cd ~/Sentry_thunder_817
source /opt/ros/jazzy/setup.bash && source install/setup.bash

ros2 launch hero2025_nav_bringup rviz_launch.py



追击还需要单独启动下方 1.2 节的 AutoAim；此命令只启动目标适配与决策。

行为树启动
ros2 launch bt decision_launch.py \
  xml_config_path:=$HOME/Sentry_thunder_817/decision/bt/config/xml/PatrolSpin.xml

录包
~/Sentry_thunder_817/scripts/record_nav_bag.sh avoid


cd ~/Sentry_thunder_817
source /opt/ros/jazzy/setup.bash && source install/setup.bash
export ACADOS_SOURCE_DIR=$HOME/acados

ros2 launch hero2025_nav_bringup modes_launch.py \
  mode:=hardware_smoke \
  profile_path:=$HOME/Sentry_thunder_817/navigation/hero2025_nav_bringup/config/robot_profiles/sentry27_onsite.yaml \
  relocalization:=small_gicp self_map:=true \
  lidar_driver:=true \
  nav2:=true use_map_server:=false use_static_layer:=false

自瞄
cd ~/Sentry_thunder_817
source /opt/ros/jazzy/setup.bash && source install/setup.bash

ros2 launch sentry_hardware_bridge bridge_only.launch.py \
  profile_path:=$HOME/Sentry_thunder_817/navigation/hero2025_nav_bringup/config/robot_profiles/sentry27_onsite.yaml \
  shm_publish_selected_target_topic:=/tracker/target

  硬件桥


cd ~/Sentry_thunder_817/vision/autoaim

# 打开录包开关（如果还没开）
sed -i 's/"estimator_record": { "enable": 0 }/"estimator_record": { "enable": 1 }/' config/switches.json

# 启动自瞄
./scripts/run_once.sh






cd ~/Sentry_thunder_817
source /opt/ros/jazzy/setup.bash && source install/setup.bash
export ACADOS_SOURCE_DIR=$HOME/acados

ros2 launch hero2025_nav_bringup modes_launch.py \
  mode:=hardware_smoke \
  profile_path:=$HOME/Sentry_thunder_817/navigation/hero2025_nav_bringup/config/robot_profiles/sentry27_onsite.yaml \
  relocalization:=small_gicp \
  prior_map:=$HOME/maps/current/prior.pcd map_bundle:=$HOME/maps/current/bundle \
  lidar_driver:=true nav2:=true use_map_server:=false use_static_layer:=false

保存地图

  source /opt/ros/jazzy/setup.bash && source ~/Sentry_thunder_817/install/setup.bash
export LD_LIBRARY_PATH=$(echo "$LD_LIBRARY_PATH" | tr ':' '\n' | grep -v '^/opt/MVS' | paste -sd:)

ros2 run small_gicp_relocalization onsite_map \
  --output ~/maps/field_$(date +%H%M) --start-pose 0 0 0


source /opt/ros/jazzy/setup.bash && source ~/Sentry_thunder_817/install/setup.bash
ros2 launch hero2025_nav_bringup rviz_launch.py



# 录包：用脚本，不要手写 ros2 bag record。统一保存到 ~/bags/（环境变量 SENTRY_BAG_DIR 可改目录），名字带时间，Ctrl-C 停止。
# 脚本保证每个包都有 metadata.yaml（关终端或进程被杀也会自动补建），并录上 /navigate_to_pose/_action/status。
~/Sentry_thunder_817/scripts/record_nav_bag.sh              # -> ~/bags/nav_HHMMSS（含 /sensors/lidar、/sensors/imu，可离线重放 LIO）
~/Sentry_thunder_817/scripts/record_nav_bag.sh mapping      # -> ~/bags/mapping_HHMMSS
RAW=0 ~/Sentry_thunder_817/scripts/record_nav_bag.sh        # 不录原始雷达和 IMU，体积小很多，但不能离线重放



cd ~/Sentry_thunder_817
source /opt/ros/jazzy/setup.bash && source install/setup.bash
ros2 launch hero2025_nav_bringup rviz_launch.py



## 0. 环境准备（每台新机器一次）

```bash
source /opt/ros/jazzy/setup.bash

# 一次性构建全部 38 个矩阵内包（41 包矩阵 = 38 required + 3 deferred，
# 依赖顺序自动解析；task-10 干净重建实测 3 min 19 s，38 包全部成功）：
# - vendored behaviortree_cpp 覆盖系统包，必须 --allow-overriding；
# - hero_mpc_controller 依赖 acados v0.5.4（源机装在 /home/ben/acados，
#   实车 thunder_sentry 装在 ~/acados），默认路径指向不存在的
#   <root>/src/third_party/acados，必须用 -D 覆盖为本机实际路径。
#   实车自建方式：git clone --branch v0.5.4 --recurse-submodules，
#   cmake -DCMAKE_BUILD_TYPE=Release -DACADOS_WITH_QPOASES=ON
#   -DBLASFEO_TARGET=X64_INTEL_HASWELL -DHPIPM_TARGET=GENERIC
#   -DCMAKE_INSTALL_RPATH='$ORIGIN' -DCMAKE_INSTALL_PREFIX=$HOME/acados，
#   make install。RPATH 必须设，否则 libacados 找不到 libhpipm/libblasfeo。
#   BLASFEO 目标按 CPU 选（无 AVX512 用 HASWELL）。
# - modes_launch.py / sim_launch.py 的 acados_lib_dir 默认读环境变量
#   ACADOS_SOURCE_DIR（缺省 /home/ben/acados）；acados 不在该路径时，
#   启动前 export ACADOS_SOURCE_DIR=$HOME/acados。
# - gz_livox_simulation 仅仿真用，需要 Gazebo Harmonic；未装 Gazebo 的
#   实车加 --packages-skip gz_livox_simulation（无其他包依赖它）。
# - super_lio / small_point_lio 的 SENTRY_LIVOX_DRIVER 默认 ON（面向 MID360
#   实车）；如需显式排除 livox 输入路径用 -DSENTRY_LIVOX_DRIVER=OFF，
#   此时 LIVOX 类型 fail-closed 拒绝启动（ROSWrapper.cpp:332-337）。
colcon build --symlink-install \
  --allow-overriding behaviortree_cpp \
  --cmake-args -DACADOS_INSTALL_DIR=$HOME/acados   # 源机为 /home/ben/acados
# 未装 Gazebo 的实车另加：--packages-skip gz_livox_simulation

# 每次打开新终端：
source install/setup.bash
```

## 1. 统一顶层启动（推荐入口）

一条命令起全车：`sentry_bringup.launch.py` 把模式矩阵收口成两档（integrated / sim）；自瞄不再是 ROS 节点，见 §1.2。

```bash
# 默认（不传 mode）= 零节点安全态：不启动任何节点、不动、不开串口
ros2 launch hero2025_nav_bringup sentry_bringup.launch.py
```

| 顶层 mode | 底层映射 | 串口主权 | 说明 |
|---|---|---|---|
| `integrated` | `hardware_smoke`（无 `device_path`）或 `bench_loopback`（有 `device_path`） | 仅 `hardware_bridge` | 整车图：定位 + 目标适配 + 决策层 + 桥 |
| `sim` | `sim_launch.py`（world/backend/headless） | 无（禁止 `device_path`） | Gazebo Sim 8 场地，零物理串口 |

### 1.1 整机（integrated）

```bash
# 台架（无实车）：PTY 环回，命令链全链路 + 决策层
ros2 launch hero2025_nav_bringup sentry_bringup.launch.py \
  mode:=integrated device_path:=/dev/pts/N

# 实车：需要完整通过验证的 profile（当前 BLOCKED，见 §2.4）
ros2 launch hero2025_nav_bringup sentry_bringup.launch.py mode:=integrated

# 实车全导航（整机 + nav2 导航栈 + 雷达驱动）：
# nav2:=true 组装完整 nav2（navigation_launch + map_server + dog_map），
# lidar_driver:=true 启动 livox 雷达驱动并 remap /sensors/*；
# 两个开关默认都是 false（fail-closed，按需打开）。
ros2 launch hero2025_nav_bringup sentry_bringup.launch.py \
  mode:=integrated nav2:=true lidar_driver:=true
```

> 该命令只代表"组装具备"(dry-run + 契约验证),**未实车验证**;首次
> 上车的手动核验清单(点云时间字段 D1、/sensors remap、录包、lifecycle
> 逐节点确认)见 `docs/deployment/nav_field_test_guide.md`。

`integrated` 不带 `device_path` 时等价 `hardware_smoke` + `vision_targets:=true`
+ `decision:=true`：目标适配与决策层一并组成，且**必须先有通过验证的
profile，否则在开串口前拒绝启动**（fail-closed）。带 `device_path` 时等价
`bench_loopback` + `decision:=true`（台架语义；`vision_targets` 因无
`map→odom→base_link` 链自动关闭）。

### 1.2 自瞄（vision/autoaim，非 ROS）

旧 ROS 自瞄栈（rm_serial_driver / armor_* / rune_* / hik_camera / rm_vision_bringup、
`vision_standalone` 模式、`vision_source` 参数）已于 2026-11-12 删除。自瞄现在是
`vision/autoaim`（纯 CMake，已加 `COLCON_IGNORE`，不参与 colcon），通过 POSIX 共享内存
（`/sentry_b2v`、`/sentry_v2b`）与 `hardware_bridge` 通信；`hardware_bridge` 是唯一的 MCU 串口主人，
并把 AutoAim 选中的目标发布到 `/tracker/target`（`target_adapter` → 决策）。
协议头只有一份：`common/sentry_hardware_bridge/include/sentry_hardware_bridge/shm_protocol.hpp`。

编译（只需一次，改代码后重做）：

```bash
cd ~/Sentry_thunder_817
cmake -S vision/autoaim -B vision/autoaim/build -DCMAKE_BUILD_TYPE=Release
cmake --build vision/autoaim/build --parallel 8
ctest --test-dir vision/autoaim/build --output-on-failure   # camera_config_test 因相机序列号不符已知失败
```

可执行文件和插件输出到 `vision/autoaim/output/`（`output/app`）。首次需要本机准备：
`vision/autoaim/models/rm2022_ft.onnx`（有意不入库）、`third_party/sophus-install`
（见 `vision/autoaim/docs/RUNTIME_ENV.md`）、`third_party/rosbag_io/3rdparty_downloads`、
`src/core/utility/foxglove/lib/libfoxglove.{a,so}`（这些都是未入库的本地依赖）。

启动顺序：**先** `hardware_bridge`/导航（§1.1，会创建共享内存；只调视觉时可用
`ros2 launch sentry_hardware_bridge bridge_only.launch.py`），**再**起 AutoAim：

```bash
cd ~/Sentry_thunder_817/vision/autoaim
./scripts/run_once.sh        # 等价于 cd vision/autoaim && ./output/app，插件组合 shm_sentry
```

AutoAim 先于 bridge 启动时会等待共享内存出现；bridge 退出后 AutoAim 在 50 ms 内判过期并清跟踪状态。
开机自启见 `vision/autoaim/scripts/install_autostart.sh`（`ros_bridge` 部分已退役，不再需要）。

### 1.3 仿真（sim）

命令式快速启动（每次启动前先 `./scripts/kill_sim.sh` 清残留）：

```bash
# 建图模式（默认）：机器人自动绕圈跑图
./scripts/kill_sim.sh
ros2 launch hero2025_nav_bringup sim_launch.py

# 导航模式：nav2 + dog_map 全栈（真实 MPC + MINCO），RViz 里 Nav2 Goal 点目标
./scripts/kill_sim.sh
ros2 launch hero2025_nav_bringup sim_launch.py mode:=navigation

# RViz（另开终端，建图/导航都适用；或在上面的命令后加 rviz:=true 一起启动）
ros2 launch hero2025_nav_bringup rviz_launch.py

# 可选参数
#   headless:=true              无 GUI 只跑 gz server
#   rviz:=true                  同时启动 RViz
#   world:=<场地名>             换场地（默认 rmuc_2026），可选值见下方「场地切换」
#   backend:=super_lio          换 LIO 后端（默认 small_point_lio）
#   relocalization:=small_gicp prior_map:=<PCD路径>
#                               导航模式叠加 small_gicp 重定位；
#                               仓库不再内置先验 PCD，需先用建图模式生成
#   relocalization:=small_gicp self_map:=true
#                               没有先验 PCD：map 坐标系 = 出发时的 LIO odom 系，
#                               节点自建地图用于 LIO 重启后找回位置（不传 prior_map）
```

**场地切换**（`world:=` 可选值，建图/导航模式通用）：

```bash
# RMUC（有先验栅格 maps/RMUC.yaml）
ros2 launch hero2025_nav_bringup sim_launch.py mode:=navigation world:=rmuc_2026   # 默认
ros2 launch hero2025_nav_bringup sim_launch.py mode:=navigation world:=rmuc_2027
ros2 launch hero2025_nav_bringup sim_launch.py mode:=navigation world:=rmuc_2024

# RMUL（无先验栅格，dog_map 用实时栅格）
ros2 launch hero2025_nav_bringup sim_launch.py mode:=navigation world:=rmul_2027
ros2 launch hero2025_nav_bringup sim_launch.py mode:=navigation world:=rmul_2024
```

| `world` | 实际加载的场地 | 出生点 (x, y) | dog_map 地图 |
|---|---|---|---|
| `rmuc_2026`（默认） | RMUC2026 | 6.35, 7.6 | 先验 `maps/RMUC.yaml` |
| `rmuc_2027` | rmuc_2027 | 6.35, 7.6 | 先验 `maps/RMUC.yaml` |
| `rmuc_2024` / `rmuc_2025` / `RMUC` | RMUC2024 | 6.35, 7.6 | 先验 `maps/RMUC.yaml` |
| `rmul_2027` / `RMUL` | rmul_2027 | 6.5, 6.6 | 实时栅格 |
| `rmul_2024` / `rmul_2025` | RMUL2024 | 4.3, 3.35 | 实时栅格 |

- 只有以上名字能用（`ALLOWED_WORLDS`），其它名字会被 `sim_launch.py` 拒绝。
- 名字以 `rmuc` 开头的场地都加载同一份 `maps/RMUC.yaml`，它来自 RMUC2024
  场地，换成 `rmuc_2026` / `rmuc_2027` 时尺寸可能对不上，见下方提示。
- 名字以 `rmul` 开头的场地没有先验图，dog_map 使用实时栅格，默认覆盖
  44×34 m（原点 -22, -17）。场地更大时用 dog_map 参数
  `fallback_origin_x/y`、`fallback_size_x/y` 调整。
- 换场地前先 `./scripts/kill_sim.sh`，建图产出的 PCD 与场地一一对应，
  不要混用。

> 先验地图须自建。原内置 `maps/RMUC.pcd` 坐标被缩小了 1000 倍，且为
> RMUC2024 场地，已删除。`maps/RMUC.pgm/yaml`（577×301 格，约
> 28.85×15.05 m）同样来自 RMUC2024 场地，而 RMUC2026 场地约 29.8×16.1 m；
> 实车静态层默认加载它，在实际场地建图后必须一并替换（PCD、PGM/YAML、
> 出发点位姿和决策路点使用同一 `map` 坐标系）。

建图完成后保存先验 PCD：

```bash
ros2 service call /localization/save_map std_srvs/srv/Trigger {}
# small_point_lio（默认）：~/.ros/small_point_lio/pcd/scan.pcd
#   （可用环境变量 SENTRY27_LIO_OUTPUT_DIR 改目录）
# super_lio：navigation/super_lio/super_lio/map/
```

现场建图（适应性训练）不需要手动处理这份 PCD：`ros2 run small_gicp_relocalization onsite_map --output DIR [--start-pose X Y YAW]` 一条命令完成保存、调平、清理和地图包生成，步骤见 `docs/deployment/relocalization.md` 的“现场建图（适应性训练）”。

零物理串口（传 `device_path` 即报错拒绝）。需要 Gazebo 资产
（`gz_livox_simulation` + `pb_rm_simulation`）。

**仿真注意事项**：

- **每次启动前先清残留**：`./scripts/kill_sim.sh`。关 Gazebo 窗口 ≠
  退出仿真（gz server + 全套节点还在后台），残留实例会让下一轮
  “机器人乱飞 / 看不到车”。正确退出 = launch 终端 `Ctrl+C`。
- `kill_sim.sh` 会先给 launch、Gazebo、LIO 和 Nav2 发送 SIGTERM，等待日志
  刷新后才清理无响应进程。不要在仿真运行期间反复执行它；需要重启时先
  `Ctrl+C` 退出当前 launch，再运行脚本。
- 建议把仿真 launch 保持在前台终端，不要用 `nohup ... &`。这样 Ctrl+C 能沿
  launch 进程树发送正常退出信号，避免 IDE 终端关闭造成“闪退”或残留节点。
- **LIO 延迟 10 s 启动**：冷启动期 CPU/仿真时钟抖动窗口内初始化的
  LIO 会不可逆发散（odom 爆表），`sim_launch.py` 已内置延迟，属
  正常设计，不是卡死。
- **发散识别**：日志出现 `Robot is out of bounds` 或 RViz 里机器人
  瞬移到几百米外 = LIO 发散，重启（kill_sim.sh + 重 launch），别硬跑。

## 2. 六模式矩阵（modes_launch.py 底层）

顶层之外，`modes_launch.py` 仍直接可用作细粒度入口。

### 2.1 只看定位（选一个后端）

```bash
# Small Point LIO（默认后端）
ros2 launch hero2025_nav_bringup modes_launch.py mode:=small_point_lio

# Super-LIO（可选后端）
ros2 launch hero2025_nav_bringup modes_launch.py mode:=super_lio
```

**用途**：定位调试。输出 `/localization/odometry`、
`/localization/cloud_registered`、动态 TF `map→base_link`；服务
`/localization/save_map`、`/localization/reset`。

### 2.2 回放测试（无传感器，合成数据驱动）

```bash
ros2 launch hero2025_nav_bringup modes_launch.py mode:=replay
```

**用途**：无硬件验证定位链路。`replay_source` 发合成点云/IMU，驱动
Super-LIO + robot_state_publisher。适合 CI 与现场前演练。

### 2.3 台架环回（PTY，命令链全链路）

```bash
# 先建一个 PTY 对，把从端路径传给 launch：
ros2 launch hero2025_nav_bringup modes_launch.py \
  mode:=bench_loopback device_path:=/dev/pts/N
```

**用途**：无实车验证完整命令链——
`test_command_source → fake_vel_transform → /control/chassis_cmd_vel →
hardware_bridge → PTY（模拟 MCU 串口）`。启动即写看门狗零帧；命令受限
（linear ≤0.5 m/s，angular ≤1 rad/s）。

### 2.4 实车冒烟（需完整 profile）

```bash
ros2 launch hero2025_nav_bringup modes_launch.py mode:=hardware_smoke
```

**⚠️ 当前 BLOCKED（硬件解锁边界）**：`sentry27.yaml` 仍是
`configured:false`，七项实车事实全部缺位——① `firmware.version`；
② `serial.stable_symlink`（`/dev/serial/by-id` 稳定设备）；③
`serial.data_bits`；④ `chassis.watchdog_timeout`（实测看门狗超时）；
⑤ `time_sync.method`/`status`；⑥ 相机序列号 + 动态云台外参；⑦ 因此
`configured` 无法置 `true`。缺任何一项、或**只**把 `configured` 抄成
`true`（事实仍为空），`python3 scripts/validate_robot_profile.py
<profile>` 都会按缺失字段逐条点名并以 exit 1 拒绝（task-10 失败矩阵对
七项逐一复验，证据 `.omo/evidence/task-10-robot-package-integration.md`）。
补齐并通过 profile 验证之前，本模式在开串口前拒绝启动。有界实车冒烟
流程（60 s 上限、物理 E-stop 先行）见 `docs/deployment/sentry27-bringup.md`。

### 2.5 冷启动重定位（`none` / `small_gicp` 二选一）

```bash
# small_gicp 重定位（需初值；prior_map 为单个 PCD 文件）
ros2 launch hero2025_nav_bringup modes_launch.py \
  mode:=hardware_smoke relocalization:=small_gicp \
  prior_map:=/data/maps/prior.pcd
```

没有任何先验地图时用 `relocalization:=small_gicp self_map:=true`（不传 `prior_map`；map 坐标系 = 出发时的 LIO odom 系，节点边走边建图，LIO 重启后靠这张图找回位置；不修正漂移，详见 `docs/deployment/relocalization.md`）。

当前 `relocalization` 只支持 `none` 与 `small_gicp`。**全局重定位（零初值）
暂时不可用**：旧的 shinji 全局重定位与 auto 梯度升级已移除，计划改用基于
Scan Context 的全局重定位。在此之前初值来自 `init_pose`/出生点先验，或 RViz
`/initialpose` 手动给定。

**含义**：所有模式下后端 odometry 都在 `odom` 帧（统一链路
`map→odom→base_link`，task 6）；`relocalization:=none`（默认）时由
bringup 层静态恒等 `map→odom` 补齐，`!= none` 时由重定位节点独占
`map→odom`。`prior_map` 缺省时启动即拒绝（`self_map:=true` 除外）。细节见
`docs/deployment/relocalization.md`。

## 3. 参数速查

顶层 `sentry_bringup.launch.py`：

| 参数 | 值 | 默认 | 说明 |
|---|---|---|---|
| `mode` | integrated / sim | 空 | 空 = 零节点安全态 |
| `backend` | super_lio / small_point_lio | small_point_lio | integrated 定位与 sim 后端 |
| `device_path` | /dev/pts/N 或 /dev/ttyUSB0 | 空 | integrated→台架环回；sim 禁止 |
| `relocalization` | none / small_gicp | none | integrated 实车路径 |
| `prior_map` | 路径 | 空 | 重定位必需 |
| `nav2` | true / false | false | integrated 实车全导航（nav2 栈 + map_server + dog_map）；默认关保 fail-closed |
| `lidar_driver` | true / false | false | integrated 实车雷达驱动（livox + /sensors remap）；默认关保 fail-closed |
| `world` / `headless` | rmuc_2026 等 / true,false | rmuc_2026 / true | sim 场地与无 GUI |

`sim_launch.py` 的 `mode`（mapping/navigation）、`relocalization`、
`prior_map`、`backend` 参数见 §1.3 的注释。

底层 `modes_launch.py`：

| 参数 | 值 | 默认 | 说明 |
|---|---|---|---|
| `mode` | super_lio / small_point_lio / replay / bench_loopback / hardware_smoke / disabled | disabled | 启动模式 |
| `backend` | super_lio / small_point_lio | small_point_lio | hardware_smoke/replay 用的后端 |
| `relocalization` | none / small_gicp | none | 冷启动重定位选择 |
| `prior_map` | 路径 | 空 | 重定位必需（单个 PCD 文件），`self_map:=true` 时不传 |
| `self_map` | true/false | false | `relocalization:=small_gicp` 无先验地图模式；与 `prior_map` / `map_bundle` 互斥 |
| `device_path` | /dev/pts/N | 空 | bench_loopback；无回退 |
| `vision_targets` | true/false | false | 定位模式可选；组合 target_adapter + autoaim_tracker |
| `decision` | true/false | false | bench_loopback / hardware_smoke 可选；组合决策层 |
| `nav2` | true/false | false | bench_loopback / hardware_smoke 可选；组合完整 nav2 栈（navigation_launch + map_server + dog_map），默认关保 fail-closed |
| `lidar_driver` | true/false | false | hardware_smoke 可选；启动 livox 雷达驱动并 remap /sensors/lidar、/sensors/imu；默认关保 fail-closed |
| `use_sim_time` | true/false | false | 必须保持 false |

## 4. 一键验证（改了代码后跑这些）

task-10 基线（`rm -rf build install log` 干净重建后，全部来自同一次真实
运行；日志与逐条输出见 `.omo/evidence/task-10-robot-package-integration.md`）：

| 门禁 | 命令 | 基线结果（exit / 计数） | 耗时 |
|---|---|---|---|
| 全量构建 | `colcon build --symlink-install --allow-overriding behaviortree_cpp --cmake-args -DACADOS_INSTALL_DIR=/home/ben/acados` | exit 0，38 包全部成功 | 3 min 19 s |
| 包矩阵 | `python3 scripts/validate_package_matrix.py` | exit 0，41 包（38 required + 3 deferred） | 0.5 s |
| 单元测试 | `python3 -m unittest discover -s scripts/tests -p 'test_*.py'` | exit 0，374 tests OK（skipped=2） | 109 s |
| 证据审计 | `python3 scripts/audit_plan_evidence.py` | exit 0（外部退役工作树缺省时 SKIPPED，可用 `SENTRY_PLAN_SOURCE_ROOT` 覆盖） | <0.1 s |
| 图契约 | `python3 scripts/runtime_contract_validation.py` | exit 0，PASS | 0.1 s |
| Nav 契约 | `python3 scripts/validate_runtime_contracts.py navigation/hero2025_nav_bringup/config/contracts` | exit 0，PASS | 0.1 s |
| 冒烟 ×7 | 七个 `smoke_*.py`（下同，按下方命令顺序） | 全部 exit 0 | 7 / 23 / 23 / 5 / 56 / 90 / 42 s |
| 接口包测试 | `colcon test --packages-select <pkg>`（三个包**逐个串行**，防 PTY/域 0 串扰） | bridge 50 tests 0 fail；target_adapter 22 tests 0 fail；bt 0 gtest 失败（106 条为遗留 lint 债，见证据注记） | 5.9 / 5.3 / 3.6 s |

```bash
# 冒烟前清理残留节点/守护（避免上一轮泄漏污染探活）：
pkill -f fake_vel_transform_node; pkill -f ros2-daemon

# 静态契约与证据完整性
python3 scripts/audit_plan_evidence.py
python3 scripts/runtime_contract_validation.py
python3 -m unittest discover -s scripts/tests -p 'test_*.py'

# 六个运行时门禁（全过 = 可以提交；task-10 基线的 7 个含已移除的 smoke_shinji）
python3 scripts/validate_runtime_contracts.py \
  navigation/hero2025_nav_bringup/config/contracts
python3 scripts/smoke_super_lio_backend.py
python3 scripts/smoke_small_point_lio.py
python3 scripts/smoke_lio_selector.py
python3 scripts/smoke_modes.py
python3 scripts/smoke_relocalization.py
python3 scripts/smoke_sentry_bringup.py

# 接口包测试（必须逐包串行，防交叉串扰）
colcon test --packages-select sentry_hardware_bridge
colcon test --packages-select target_adapter
colcon test --packages-select bt
```

跑完导航想看图：`scripts/nav_record.sh` 录 bag，`python3 scripts/nav_report.py <bag> --map ...` 生成单文件 HTML 报告（轨迹、速度、定位状态带、重定位事件），见 `docs/deployment/nav_visualization.md`。

## 5. 停止与回退

- 停一切：`ros2 launch hero2025_nav_bringup sentry_bringup.launch.py`
  （顶层默认 = 零节点）或 `ros2 launch hero2025_nav_bringup modes_launch.py`
  （底层默认 disabled）
- 代码回退：见 `docs/deployment/rollback.md`（逆依赖序 revert；主仓库
  `d96408c` 为原始基线）。
