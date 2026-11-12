# PORTING.md — 换车部署清单

把本包部署到另一台车/另一台机器的完整步骤。所有"车差异"都已收敛到配置文件，**换车不改代码、不重编译协议**。

## 1. 打包传输（关键：不能只 git clone）

仓库里有一批 **git 未跟踪但构建/运行必需** 的文件，`git clone` 会缺：

| 未跟踪文件 | 作用 | 缺了会怎样 |
|---|---|---|
| `src/core/utility/foxglove/lib/libfoxglove.so` | vendored foxglove SDK 预编译库 | 链接失败 |
| `third_party/Sophus-src/` + `third_party/sophus-install/` | 本地引导的 Sophus（头文件库，跨架构） | 需重新联网 bootstrap |
| `third_party/rosbag_io/`（**整个目录**，0 文件进 git） | rosbag_io 库本体 + `3rdparty_downloads/` 五依赖源码（Fast-CDR/zstd/lz4/mcap/sqlite3） | 缺整个目录直接链接失败；整目录随包拷贝可完全离线构建 |

因此**必须整目录拷贝**（在源机器上执行）：

```bash
rsync -a --exclude .omo --exclude .codegraph --exclude build --exclude output \
    /home/ben/VSG/AutoAim_Thunder_826/ <用户>@<车机>:~/VSG/AutoAim_Thunder_826/
```

## 2. 目标机环境

| 依赖 | 版本 | 备注 |
|---|---|---|
| Ubuntu / GCC | 22.04 / 11+（C++20） | x86_64 与 arm64 均可（HikSDK 双架构随仓，按 `CMAKE_SYSTEM_PROCESSOR` 自动选） |
| CMake | ≥ 3.22 | |
| OpenCV | ≥ 4.6 | `apt install libopencv-dev` |
| Eigen3 / Ceres | 3.4 / 2.x | `apt install libeigen3-dev libceres-dev` |
| glog / Boost | 0.4+ / 1.74+ | `apt install libgoogle-glog-dev libboost-all-dev` |
| OpenVINO | 2025.4.0 | **默认路径写死 `/opt/intel/openvino_2025.4.0`**（`CMakeLists.txt:45`）；装在别处传 `-DOpenVINO_DIR=...` |
| ROS 2 jazzy | 仅 `ros_bridge/` 需要 | 不部署决策桥可不装 |

## 3. 构建

```bash
# 常规（首次 configure 需联网一次，拉 rosbag_io 五依赖）
cmake -S . -B build -DCMAKE_BUILD_TYPE=Release
cmake --build build --parallel 2
ctest --test-dir build --output-on-failure   # 17 项应全绿
```

**离线构建**（车机无外网时，直接复用随仓的 3rdparty_downloads，已验证）：

```bash
D=$PWD/third_party/rosbag_io/3rdparty_downloads
cmake -S . -B build -DCMAKE_BUILD_TYPE=Release \
  -DFETCHCONTENT_SOURCE_DIR_FAST_CDR=$D/fast_cdr \
  -DFETCHCONTENT_SOURCE_DIR_ZSTD=$D/zstd \
  -DFETCHCONTENT_SOURCE_DIR_LZ4=$D/lz4 \
  -DFETCHCONTENT_SOURCE_DIR_MCAP_SRC=$D/mcap \
  -DFETCHCONTENT_SOURCE_DIR_SQLITE3_SRC=$D/sqlite3
cmake --build build --parallel 2
```

可选：`ros_bridge/` 为独立 colcon 工程（需 ROS 2 jazzy）：`cd ros_bridge && colcon build --symlink-install`。

**运行布局铁律**：`./output/app` 必须位于仓库根的 `output/` 下——配置/模型按可执行文件相对路径定位（`/proc/self/exe` → 上两级），换目录启动找不到 config。

## 4. 换车必改清单

| # | 文件 | 键 | 当前值（826 车/台架） | 说明 |
|---|---|---|---|---|
| 1 | `config/plugins/CameraManager.json` | `serial_number` | `DA9047663`（台架前相机） | **车载前相机为 `DA9066115`**（文件内注释有记录）；曝光/增益/ROI 按新车实测调 |
| 2 | `config/plugins/RearCameraManager.json` | `serial_number` | `DA9047663` | 车载后相机序列号，按实车改 |
| 3 | `config/plugins/camera_info.yaml` / `camera_info_rear.yaml` | 内参整组 | fx 2430.29 / 1774.22 等 | rear 文件头已标注 **"需上车核对 (G16)"**，换相机必须重标定 |
| 4 | `config/plugins/TrackerManager.json` | `gimbal_to_camera_optical` | xyz `[0.15, 0, -0.01]`，rpy `[-π/2, 0, -π/2]` | 云台→相机外参，换装必须重测 |
| 5 | `config/plugins/TrackerManager.json` + `PlannerControl.json` | `rune` 块弹道参数 | 弹速 28.0 等 | 两文件必须同值（启动交叉断言）；大符弹道另见 `config/power_rune.json`（`rune_engine=power_rune` 时生效） |
| 6 | `config/plugins/ReceiveDecoder.json` / `SendEncoder.json` | `device` | `/dev/ttyACM0` | 按 `docs/STARTUP.md` §9.1 配 udev 固化为 `/dev/rm_mcu`；baud 115200 冻结不可改；`timestamp_offset` 0.006 按实车核对 |
| 7 | `config/runtime_config.json` | `loading_plugin_list` | `debug_no_serial`（台架默认） | **上车改为 `plugins`**（或 `scripts/use_profile.sh plugins`） |
| 8 | `config/plugins/DecisionBridge.json` | `ros_side_host` | `127.0.0.1` | 仅当决策桥跑在另一台机器时改为对方 IP（`ros_bridge` 侧 `frame_host` 同步改）；同机部署不动 |

## 5. 不需要改的

- 串口协议、话题名、baud：**编译期冻结**（字节级 MCU 契约），换车不变
- `robot_id` / 队伍颜色：来自裁判系统串口实时数据，无硬编码
- ONNX 模型：跨架构（OpenVINO CPU 插件），amd64/arm64 通用
- `models/`、HikSDK、全部 third_party：随仓自带

## 6. 上车验证

```bash
ctest --test-dir build --output-on-failure        # 1) 全绿
scripts/use_profile.sh debug_no_serial && ./output/app   # 2) 台架链路无 FATAL
scripts/use_profile.sh plugins                    # 3) 切生产 profile 上车
# foxglove 调试: ws://<车机IP>:8765
```

大符链路上车核对另见 `docs/POWER_RUNE_INTEGRATION.md` 的 7 项清单。
