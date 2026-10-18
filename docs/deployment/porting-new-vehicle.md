# porting-new-vehicle.md — 换车部署清单

把本工作空间部署到另一台哨兵/另一台机器的完整步骤。车差异集中在 `robot_profiles`、`launch_params` 与若干 yaml，**换车不改代码**。

## 1. 打包传输（关键：不能只 git clone）

git 未跟踪但**运行必需**的文件，`git clone` 会缺：

| 未跟踪文件 | 作用 | 缺了会怎样 |
|---|---|---|
| `navigation/super_lio/super_lio/map/map.pcd` + `map/PCD/` | 场地先验地图 | 定位/导航无法工作，且无法从 git 恢复 |

因此**必须整目录拷贝**（在源机器上执行；build/install/log 为编译产物已清理，目标机重编即可）：

```bash
rsync -a --exclude .omo --exclude .codegraph --exclude build --exclude install --exclude log \
    /home/ben/VSG/Sentry_thunder_817/ <用户>@<车机>:~/VSG/Sentry_thunder_817/
```

## 2. 目标机环境

| 依赖 | 版本/位置 | 备注 |
|---|---|---|
| ROS 2 | jazzy | `source /opt/ros/jazzy/setup.bash` |
| Python | ≥ 3.12 | 脚本要求（jazzy 自带 3.12 即可） |
| acados | v0.5.4 | MPC 依赖；源机在 `/home/ben/acados`，目标机自建后构建传 `-DACADOS_INSTALL_DIR=<路径>`（见 `STARTUP.md`） |
| 其余 | rosdep 解析 | `rosdep install --from-paths . --ignore-src -r -y` |

## 3. 构建

```bash
cd ~/VSG/Sentry_thunder_817
source /opt/ros/jazzy/setup.bash
colcon build --symlink-install --cmake-args -DACADOS_INSTALL_DIR=<目标机acados路径>
```

清理掉的编译产物（livox SDK lib、obstacle 插件 .so、teaserpp build、顶层 build/install/log）**全部随 colcon build 自动再生**，无需手工处理。

## 4. 换车必改清单

| # | 文件 | 键/字段 | 当前值（本车） | 说明 |
|---|---|---|---|---|
| 1 | `navigation/hero2025_nav_bringup/config/robot_profiles/sentry27.yaml` | `lidar.ip` / `host_ip` | `192.168.1.155` / `192.168.1.50` | MID360 雷达 IP 与主机 IP，按新车网段改；端口 56100-56500 同步 |
| 2 | `common/livox_ros_driver2/src/config/MID360_config.json` | host/lidar IP | `192.168.1.50` / `192.168.1.155` | **必须与 sentry27.yaml 一致** |
| 3 | `navigation/hero2025_nav_bringup/config/robot_profiles/sentry27.yaml` | 串口 VID/PID | `0483:5740`，baud 115200 | 换电控/线束需重核；稳定方案用 `/dev/serial/by-id/`（见 `docs/deployment/sentry27-bringup.md`） |
| 4 | `navigation/hero2025_nav_bringup/config/robot_profiles/sentry27.yaml` | `lidar_to_base` / `imu_to_base` | z `0.66` / `[-0.011, -0.02329, 0.70412]` | 传感器安装外参，换装机必须重测 |
| 5 | `navigation/hero2025_nav_bringup/urdf/sentry27.urdf` | lidar_link / imu_link joint | 同上数值 | 与 profile 外参保持一致 |
| 6 | `vision/rm_vision_bringup/config/launch_params.yaml` | `front/rear_camera_serial` | 前 `DA9066115` / 后 `DA9047663` | 换相机改序列号；`odom2camera` 外参 `0.15 0.0 -0.01` 同步重测 |
| 7 | `vision/rm_vision_bringup/config/node_params.yaml` | `device_name` | `/dev/ttyACM0` | 自瞄串口；`detect_color` 两处默认不一致（armor_detector=0 / openvino=1），上车核对红蓝 |
| 8 | `vision/rm_serial_driver/config/serial_driver.yaml` | device | `/dev/ttyACM0` | 同上 |
| 9 | `decision/bt/config/yaml/refree_pub_param.yaml` | `robot_id` | `7` | 按目标车参赛 ID 改 |
| 10 | `decision/bt/config/yaml/decision_node_param.yaml` | `is_red_team_` | `false` | 按队伍红蓝改（比赛日确认） |
| 11 | `navigation/hero2025_nav_bringup/config/nav2_params.yaml` | `robot_radius` / 速度上限 | `0.17` / `[3.0, 3.0, 3.5]` | 按新车型尺寸改 |
| 12 | 场地资产 | `maps/RMUC.*`、`decision/bt/config/xml/RMUC_*.xml` 路点树 | RMUC 场地 | **换场地必须换**：地图 + BT 路点（默认树 `RMUC_26_5_29.xml`）+ 重定位先验图（`prior_map:=` 参数，见 `STARTUP.md`） |

## 5. 已知机器残留（不影响拷贝部署，排查时留意）

| 位置 | 内容 | 性质 |
|---|---|---|
| `navigation/hero_mpc_controller/model/c_generated_code/Makefile` | `/home/liu/miniconda3` python3.13 路径 | acados 代码生成产物（他人机器）；若构建触发报错，重新 codegen 或修路径 |
| `navigation/global_localization/shinji/config/config.json` | `globalmap_directory: /share/mapping_ws/...` | 上游机器路径，启用 shinji 时按实际改 |
| `scripts/` 多个验证脚本 | 默认 `SENTRY_PLAN_SOURCE_ROOT`、`/home/ben/VSG/参考/...`、`sentry_526night (superlio)` | 仅开发验证用，可用环境变量覆盖，不影响运行 |
| `STARTUP.md` 示例 | `/home/ben/acados`、`/data/maps/` | 示例路径，按目标机实际替换 |

## 6. 验证

```bash
source install/setup.bash
python3 scripts/smoke_modes.py          # 模式总装冒烟
python3 scripts/smoke_lio_selector.py   # LIO 后端
pytest scripts/tests                    # 合同测试
```

上电全链验证流程见 `STARTUP.md` 与 `docs/deployment/nav_field_test_guide.md`。
