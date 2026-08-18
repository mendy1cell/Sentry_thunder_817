# Sentry27 启动手册

本手册覆盖归一化集成后的全部启动方式。仓库根目录即统一 colcon 工作区，
所有命令都从 `/home/ben/VSG/Sentry_thunder_817` 目录执行。

## 0. 环境准备（每台新机器一次）

```bash
source /opt/ros/jazzy/setup.bash

# 一次性构建全部 37 个矩阵内包（依赖顺序自动解析）：
# - vendored behaviortree_cpp 覆盖系统包，必须 --allow-overriding；
# - hero_mpc_controller 依赖 acados（装在 /home/ben/acados，v0.5.4），
#   默认路径指向不存在的 <root>/src/third_party/acados，必须用 -D 覆盖。
colcon build --symlink-install \
  --allow-overriding behaviortree_cpp \
  --cmake-args -DACADOS_INSTALL_DIR=/home/ben/acados

# 每次打开新终端：
source install/setup.bash
```

## 1. 最常用：默认启动（安全，无动作）

```bash
ros2 launch hero2025_nav_bringup modes_launch.py
```

**什么都不启动**——没有节点、没有运动、没有串口。这是设计上的默认值：
只有显式指定模式和（必要时）通过验证的 profile，系统才会动。任何不确定
的情况下，先用这一条。

## 2. 各用途启动方式

### 2.1 只看定位（选一个后端）

```bash
# Super-LIO（默认推荐）
ros2 launch hero2025_nav_bringup modes_launch.py mode:=super_lio

# Small Point LIO
ros2 launch hero2025_nav_bringup modes_launch.py mode:=small_point_lio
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

**⚠️ 当前 BLOCKED**：`sentry27.yaml` 仍是 `configured:false`，缺失
firmware 版本、by-id 设备、data_bits、看门狗超时、时间同步、相机外参等
实车事实。补齐并通过 `scripts/robot_profile_validation.py` 之前，本模式
在开串口前拒绝启动。流程见 `docs/deployment/sentry27-bringup.md`。

### 2.5 冷启动重定位（任意位姿开机，三选一）

```bash
# 第一梯队：small_gicp 重定位（需初值；PCD 文件）
ros2 launch hero2025_nav_bringup modes_launch.py \
  mode:=hardware_smoke relocalization:=small_gicp \
  prior_map:=/data/maps/prior.pcd

# 第二梯队：shinji 全局重定位（零初值；地图目录）
ros2 launch hero2025_nav_bringup modes_launch.py \
  mode:=hardware_smoke relocalization:=shinji \
  prior_map:=/data/maps/field_map/

# 梯度升级：先 small_gicp，连续失败自动唤起 shinji 喂回种子
ros2 launch hero2025_nav_bringup modes_launch.py \
  mode:=hardware_smoke relocalization:=auto \
  prior_map:=/data/maps/field_map/
```

**含义**：所有模式下后端 odometry 都在 `odom` 帧（统一链路
`map→odom→base_link`，task 6）；`relocalization:=none`（默认）时由
bringup 层静态恒等 `map→odom` 补齐，`!= none` 时由重定位节点独占
`map→odom`。`prior_map` 缺省时启动即拒绝。细节见
`docs/deployment/relocalization.md`。

## 3. 参数速查

| 参数 | 值 | 默认 | 说明 |
|---|---|---|---|
| `mode` | super_lio / small_point_lio / replay / bench_loopback / hardware_smoke / disabled | disabled | 启动模式 |
| `backend` | super_lio / small_point_lio | super_lio | hardware_smoke/replay 用的后端 |
| `relocalization` | none / small_gicp / shinji / auto | none | 冷启动重定位选择 |
| `prior_map` | 路径 | 空 | 重定位必需（PCD 文件或目录） |
| `device_path` | /dev/pts/N | 空 | 仅 bench_loopback；无回退 |
| `use_sim_time` | true/false | false | 必须保持 false |

## 4. 一键验证（改了代码后跑这些）

```bash
# 静态契约与证据完整性
python3 scripts/audit_plan_evidence.py
python3 scripts/runtime_contract_validation.py
python3 -m unittest discover -s scripts/tests -p 'test_*.py'

# 六个运行时门禁（全过 = 可以提交）
python3 scripts/validate_runtime_contracts.py \
  navigation/hero2025_nav_bringup/config/contracts
python3 scripts/smoke_super_lio_backend.py
python3 scripts/smoke_small_point_lio.py
python3 scripts/smoke_lio_selector.py
python3 scripts/smoke_shinji.py
python3 scripts/smoke_modes.py
python3 scripts/smoke_relocalization.py
```

## 5. 停止与回退

- 停一切：`ros2 launch hero2025_nav_bringup modes_launch.py`（默认 disabled）
- 代码回退：见 `docs/deployment/rollback.md`（逆依赖序 revert；主仓库
  `d96408c` 为原始基线）。
