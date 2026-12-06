# 启动命令速查（STARTUP）

RM AutoAim 插件框架的部署、启动、日志与调参命令速查。仓库根以下简写为 `./`。

---

## 1. 首次部署

按顺序执行：编译 → 测试 → 冒烟预检。

```bash
# 1) 编译（对齐 docs/RUNTIME_ENV.md；依赖见该文档 §1，Sophus 引导见 §2）
cmake -S . -B build -DCMAKE_BUILD_TYPE=Release
cmake --build build --parallel 2

# 2) 单测
ctest --test-dir build --output-on-failure

# 3) 无设备冒烟预检（脚本自动全新构建 + ctest + pty 串口链路证据链）
./scripts/smoke.sh
```

产物统一输出到 `output/`，主程序为 `output/app`。任何一步报错先回查
docs/RUNTIME_ENV.md 的依赖清单（OpenVINO 2025.4.0、Ceres、OpenCV 4.6、
glog、GTest）。

---

## 2. 日常启动三种方式

### ① 手动前台（调试用，未装自启时的默认方式）

```bash
./output/app                    # 或 ./scripts/run_once.sh
timeout 10 ./output/app         # 限时跑 10s：应优雅降级存活，无 FATAL
```

主程序是 `while(true)` 无退出路径，无设备时仅限频 WARN 不退出；Ctrl-C 结束。
GLOG 日志**直接写 stderr，默认即可看到 INFO 级**（无本地落盘文件——想存档用
重定向：`./output/app 2>&1 | tee run.log`）。

### ② systemd 后台（**仅当已按 §3 装过自启**）

> 前提自检：`systemctl list-unit-files | grep -q rm-autoaim && echo 已托管 || echo 未安装——用方式①`
> 未安装的机器执行以下命令会报 `Unit rm-autoaim.service not found`。

```bash
sudo systemctl start   rm-autoaim.service
sudo systemctl stop    rm-autoaim.service
sudo systemctl restart rm-autoaim.service
sudo systemctl status  rm-autoaim.service
```

`Restart=always` 兜底：崩溃 3s 后自动拉起；日志统一进 journal（见 §4）。

### ③ 开机自启（enable 的含义）

`systemctl enable` 只是把服务注册进 `multi-user.target` 的开机依赖，**并不会
立即启动**；配合 `enable --now`（安装脚本用的就是它）才等于"开机自启 + 立即
启动一次"。日常手动 `systemctl start` 与开机自启互不影响。

---

## 3. 安装开机自启

```bash
# 安装（写入 unit + enable --now，默认只装主服务）
sudo bash scripts/install_autostart.sh

# 交互终端下会询问是否一并安装 ROS 桥；也可显式指定：
sudo bash scripts/install_autostart.sh --with-bridge

# 预览将要写入的 unit 与命令清单（不执行、不需要 sudo）
DRYRUN=1 bash scripts/install_autostart.sh install
```

- **--with-bridge 何时需要**：仅哨兵 / 有 ROS 决策层的车。ROS 桥
  `rm_frame_bridge` 是独立 colcon 工作空间（`ros_bridge/`），把自瞄结果经
  ROS2 话题送往决策层；没有 ROS 决策层就别装，省一个常驻进程。
- 装 bridge 的前提是 `ros_bridge/install/setup.bash` 已存在（已在
  `ros_bridge/` 下 `colcon build` 过）；缺失时脚本会跳过并提示。
- 脚本不硬编码仓库路径：从自身位置向上解析仓库根，仓库整体挪目录后重跑一次
  安装即可。

---

## 4. 日志查看

```bash
# systemd 托管时主程序 stdout/stderr 全部进 journal（StandardOutput/Error=journal）
journalctl -u rm-autoaim -f                          # 跟随实时输出
journalctl -u rm-autoaim -n 100                      # 最近 100 行
journalctl -u rm-autoaim --since "10 min ago"        # 按时间窗
journalctl -u rm-autoaim --since today | grep -i error

# ROS 桥日志同理
journalctl -u rm-bridge -f
```

- **未装自启的机器没有 journal 可看**：前台跑日志就在终端（GLOG 直写 stderr，
  默认含 INFO 级，无本地落盘文件）。要留档用 `./output/app 2>&1 | tee run.log`。
- 托管时同一份 stderr 日志进 journal，`journalctl -u rm-autoaim` 与前台终端输出
  内容一致。

---

## 5. 无串口启动（无 C 板调试）

**原理**：程序不依赖串口也能活——串口打开失败只限频 WARN 重连、不退出。但自瞄链的
ECSData（云台姿态 yaw/pitch/roll + 敌色）生产者**唯一**是 `ReceiveDecoder`（真串口
0x5A 冻结协议）；没有 C 板就没有 0x5A → 没有姿态 → 相机/跟踪/选靶/发弹全链饿死
（无任何输出，但进程存活）。敌色链**裁判优先**：任一 0x5D robot_status 送达我方
team_color 后，敌色 = 己方反色（`opposite()`），**覆盖** 0x5A detect_color；0x5D
到达前回退 0x5A detect_color 直接映射（原行为）。`MockReceiveDecoder` 是绕开串口的
启动路径：它声明与真 `ReceiveDecoder` 完全相同的四个输出 channel（`ecs`/`control`/
`referee`/`gimbal_state`），process() 以 ~100Hz 节流发布**合成** ECSData
（mode=AutoAim、is_start/is_ready=true、yaw/pitch/roll 取
`config/plugins/MockReceiveDecoder.json` 固定值默认 0；敌色由 `team_color`
（**我方色**，缺省 Red → 敌 Blue）经同一 `opposite()` 原语推导——与真解码器
裁判优先链同源，现值 Blue → 敌红；旧键 `my_color` 静默忽略），并发布一次
`gimbal_state`（small_yaw_ready=true，后端盲跟硬门控）与一次
`RefereeData{team_color}`（模拟"裁判已定色"稳态，受 switches.json
`referee.enable` 门控）。control 只声明不发布，无消费者受影响。

**完整启动 = 切列表 + 启动两步**（`use_profile.sh` 只改配置不启动程序）：

```bash
# 无 C 板调试首选：真相机 + Mock 合成姿态（不需串口）
bash scripts/use_profile.sh debug_no_serial
./output/app                              # 真正启动；Ctrl-C 结束
# 已装自启（§3）的机器第二步换成：sudo systemctl restart rm-autoaim

# 连相机都没有：合成图源全链（注意：debug_sim 仍用真串口 ReceiveDecoder 提供
# ECSData，无 C 板时同样饿死——完全无串口请用上面的 debug_no_serial）
bash scripts/use_profile.sh debug_sim
./output/app
```

列表切换是幂等的（已处于目标列表时打印 `no change`）；**列表已切换过的机器，
日常启动只需 `./output/app` 一条**。

**四套列表适用场景对比**：

| loading_plugin_list | 图源 | 姿态(ECSData) 源 | 串口依赖 | 适用场景 |
|---|---|---|---|---|
| `plugins` | 真实前后相机 | 真串口 ReceiveDecoder | 需要 | 生产全链 |
| `debug_armor` | 真实前相机 | 真串口 ReceiveDecoder | 需要 | 精简前向链调试（无后视 / 决策桥） |
| `debug_sim` | 合成帧 DebugCameraSource | 真串口 ReceiveDecoder | 需要 | 无相机全链调试（仍需串口） |
| `debug_no_serial` | 真实前相机 | MockReceiveDecoder 合成 | **不需要** | **无 C 板调试（首选）** |

**恢复生产**：`bash scripts/use_profile.sh plugins` 后重启。

**gen2 检测器（全 profile 生效）**：gen1 NN 链已于 2026-08-27 退役（owner 批准，
回滚锚点 tag `gen1-baseline`）。八套 profile 全部运行 gen2 检测器——前相机
`ThunderDetector`、后视 `RearThunderDetector`（同 `libNNdetect_lib.so` 注册，
配置见 `config/plugins/ThunderDetector.json` / `RearThunderDetector.json`）。
`*_thunder` 四套名字保留为内容相同的别名（兼容既有脚本/习惯），与原四套
成员完全一致：

```bash
bash scripts/use_profile.sh debug_no_serial            # 无串口调试（首选）
bash scripts/use_profile.sh debug_no_serial_thunder    # 同上（别名）
```

**注意**：`MockReceiveDecoder` 与真 `ReceiveDecoder` 声明了完全相同的输出 channel，
Context 对 LatestChannel 强制"至多一个生产者"——二者**不得**放进同一列表。一旦同
列表，启动期直接抛 `LatestChannel can have at most one producer` 中止（天然防呆，
不会误配跑出脏数据）。

---

## 6. Foxglove 可视化

插件通过 `src/core/utility/foxglove_viz/` 的 DataPublisher（曲线/数值）、
ImagePublisher（JPEG 图像）与 EntityPublisher（3D 几何）把运行数据实时推到
[Foxglove Studio](https://foxglove.dev/)（接口用法详见
`src/core/utility/foxglove_viz/README.md`）。

**连接**：Foxglove Studio → Open connection → `ws://<车载机IP>:8765`
（SDK 为 foxglove-sdk-cpp v0.16.0，Studio 自动协商 subprotocol）。WebSocket
服务器是懒加载全局单例，绑定地址与端口在启动时从 `config/visualize.json`
的 `foxglove.host/port` 读取。

### 6.1 可视化开关系统：config/visualize.json

可视化的**唯一配置入口**是 `config/visualize.json`——原
`config/runtime_config.json` 的 `visualize` 键已删除，语义迁移至此。全库
统一 0/1 整数（与 power_rune.json 家风一致，不用 true/false）：

| 键 | 作用 | 生效方式 |
|---|---|---|
| `enable` | 总闸：关闭后全部发布路径零开销静默（含 power_rune 的 14 个话题） | 热重载 |
| `windows.enable` | OpenCV 本地调试窗口（继承原 runtime_config `visualize` 键的语义） | 启动一次性读取，改后需重启 |
| `foxglove.host` / `foxglove.port` | WebSocket server 绑定地址（默认 `0.0.0.0:8765`） | 启动时读取，改端口需重启 |
| `modules.<模块>.<键>` | 每话题开关；**缺键 = 关** | 热重载 |

**热重载语义**（`enable` / `modules` 随查询刷新）：mtime 检测限频 ≥1s 一次；
文件写坏时保留上一份好配置继续用，修好后自动重读。话题开关 0→1 时下一帧
自动懒创建 publisher，无需重启进程。

### 6.2 话题总表

| 话题 | 开关键 | 默认 | 内容 |
|---|---|---|---|
| `/image_front` | `detector.image_front` | 1 | 前端 JPEG 检测框流 ~15Hz |
| `/image_rear` | `detector.image_rear` | 1 | 后端 JPEG 检测框流 ~15Hz |
| `/det_metrics_front` | `detector.metrics` | 1 | 前端推理耗时/检出数 |
| `/det_metrics_rear` | `detector.metrics` | 1 | 后端推理耗时/检出数（注意与前端共用一个开关） |
| `/tracker_state` | `tracker.state` | 1 | yaw/v_yaw/NIS/tracking/装甲数 |
| `/tracker_pos` | `tracker.pos` | 1 | 跟踪中心 xc/yc/za（odom） |
| `/scene_track` | `tracker.scene` | 1 | 3D 整车模型 ~30Hz |
| `/pnp_armor` | `pnp.armor_pose` | 0 | 每装甲 PnP 解算：相机系 xyz/距离/yaw角/odom 系 xyz（数组） |
| `/pnp_reproj` | `pnp.reprojection` | 0 | PnP 重投影误差 refineYaw 前后对比 |
| `/scene_pnp_raw` | `pnp.scene_raw` | 0 | 3D 原始 PnP 装甲观测（滤波前，青色球） |
| `/rune_pnp_pose` | `pnp.rune_pose` | 0 | legacy 大符 EKF 中心/距离/角度 |
| `/rear_obs` | `rear.obs` | 1 | 后相机每帧装甲观测（检出数、编号、大小装甲、相机系坐标、相对偏航角 deg、距中心像素） |
| `/rear_state` | `rear.state` | 1 | 后相机盲跟状态机（IDLE/ACQUIRING/HANDOFF）、选靶来源、big_yaw / handoff_yaw / 偏航误差 |
| `/scene_rear` | `rear.scene` | 1 | 3D 后相机目标指向箭头与盲跟锁定点（odom 系 ~30Hz） |
| `/referee_status` | `referee.status` | 1 | 裁判系统状态（available/link_live/age_s/比赛阶段/剩余时间/本机ID/血量/热量/己方色/敌方色）；未收到数据时 available=false，不报错 |
| `/referee_hp` | `referee.hp` | 1 | 裁判系统红蓝双边 16 单位血量（available + red/blue 1~5/7/前哨站/基地）；未收到数据时 available=false |
| power_rune 14 话题 | power_rune.json debug 块 | 0 | 大符 power_rune 引擎调试（受总闸管控，细粒度开关仍在 power_rune.json） |

**话题迁移提醒**：原 `/nn_detector_thunder`（`latency_ms`/`det_count`）已
拆分为 `/det_metrics_front` + `/det_metrics_rear`——旧 Foxglove 面板布局
需重拖一次这两个新话题。

注意 `/scene_track` **仅在跟踪建立后发布**——镜头前没有装甲板时该 topic
无数据是正常现象（Plot 上 `tracking=0` 可佐证）。

**面板布局建议**：
- **Image 面板** ← `/image_front`：看画框与编号。
- **3D 面板** ← `/scene_track`（frame 选 `odom`）：看小陀旋转与预测模型；
  PnP 观测复核可加开 `/scene_pnp_raw`（默认关，`pnp.scene_raw` 置 1）。
- **Plot 面板** ← `/tracker_state` + `/det_metrics_front`：调滤波参数主
  战场；PnP 精度排查加开 `/pnp_armor` + `/pnp_reproj`（默认关）。

**开销提醒**：比赛前想彻底关可视化，把 `enable` 清零即可——全部发布路径
零开销静默（含 power_rune 的 14 个话题）；开启时 JPEG 限流 15 Hz，且数据
只在有订阅者时走网络，正式比赛可不连 Studio。

---

## 7. 换插件列表运行

`config/runtime_config.json` 的 `loading_plugin_list` 选择运行哪组插件
（`plugins` 生产全链 / `debug_armor` 精简前向链 / `debug_sim` 合成帧全链 /
`debug_no_serial` 无串口调试；四套对比见 §5）。
**改配置不用重编译，改完重启即生效：**

```bash
# 推荐：一键切换（幂等，自动校验列表名并打印当前成员）
bash scripts/use_profile.sh debug_sim

# 等价手改（例：切到合成帧调试全链，无相机也能跑通检测→跟踪→选靶）：
sed -i 's/"loading_plugin_list": "plugins"/"loading_plugin_list": "debug_sim"/' config/runtime_config.json

# systemd 托管：
sudo systemctl restart rm-autoaim     # 已装自启（§3）时才可用；未装直接前台 ./output/app

# 手动前台：
./output/app
```

注意：`debug_sim` 使用 DebugCameraSource 合成帧，与真实相机（CameraManager）
同发布 `image_front` 话题，**不得**与 CameraManager 放进同一列表。

### 7.1 多车部署（每车一份配置，一份代码）

不同车的 MCU 固件协议可能不同（目前两套方言：`sentry` = thunder_sentry_new401、
`warehouse` = thunde_warehouse_2025）。部署一台车 = 定三个文件：

| 文件 | 管什么 | 本车（warehouse）取值 |
|---|---|---|
| `config/runtime_config.json` | 插件列表（`loading_plugin_list`） | `thunder_warehouse`（前端链+真串口，无后端无桥） |
| `config/switches.json` | 协议方言（`dialect`，启动时读取，非法值启动即中止）+ 模块开关（热重载） | `dialect: "warehouse"`，`referee.enable: 1` |
| `config/visualize.json` | 可视化（见 §6.1） | 按需 |

```bash
bash scripts/use_profile.sh thunder_warehouse   # 列表切换
# config/switches.json 确认 "dialect": "warehouse"
./output/app   # 启动日志应有 "[SendEncoder] protocol dialect = warehouse"
```

- `dialect` 只在启动时读取（运行中不热切）；`switches.json` 文件缺失时回退
  `sentry` 方言并打 WARNING（老车零影响）。
- `modules.referee.enable` 热重载（缺省=开）：关掉后 0x5B/0x5C/0x5D 帧不再
  发布到 referee 通道（MockReceiveDecoder 的一次性 `RefereeData{team_color}`
  同受此门控），其余通道不受影响。
- warehouse 车的 referee 数据目前 **MCU 侧尚未发送**——固件待办见
  `docs/MCU_TODO_thunde_warehouse.md`（含字节布局表，可直接交电控）。
- 新车接入：`switch_config.hpp` 加 `Dialect` 枚举值 → `packet_encoder` 位域
  分支 → `runtime_config.json` 加列表 → `switches.json` 换 `dialect`。

---

## 8. 改参数调车流程

插件参数在 `config/plugins/*.json`，每改一处：

```bash
./output/app                          # 未装自启：前台跑（先 Ctrl-C 停旧实例）
sudo systemctl restart rm-autoaim     # 已装自启（§3）时才可用
```

常见调车参数：

| 文件 | 关键参数 |
|---|---|
| `config/plugins/ReceiveDecoder.json` | `device`（串口路径）、`baud` |
| `config/plugins/SendEncoder.json` | `device`（串口路径）、`baud` |
| `config/plugins/CameraManager.json` | `serial_number`（相机序列号）、`exposure_time`、`gain` |
| `config/plugins/RearCameraManager.json` | 后相机同字段 |
| `config/plugins/ThunderDetector.json` | 模型路径 / 阈值（前相机 gen2 检测器） |
| `config/plugins/PlannerControl.json` | 选靶 / 发弹相关参数 |

改完看 journal 确认对应插件 "config ok" 加载新值。

---

## 9. 常见问题

### 9.1 串口设备名漂移（ttyACM）

Linux 按枚举顺序给 `ttyACM*` 编号，拔插后 `/dev/ttyACM0` 可能变成别的号，
导致 ReceiveDecoder/SendEncoder 打不开串口。解决：用 udev 按 VID:PID 固定
符号链接。

```bash
# 先查真实 VID:PID
lsusb      # 例：Bus 001 Device 003: ID 0483:5740 STMicroelectronics STM32 Virtual COM Port
           #     该行 VID=0483 PID=5740
```

```bash
# /etc/udev/rules.d/99-rm-serial.rules  （**** 用上面查到的真实值替换）
SUBSYSTEM=="tty", ATTRS{idVendor}=="****", ATTRS{idProduct}=="****", SYMLINK+="rm_mcu"
```

```bash
sudo udevadm control --reload-rules && sudo udevadm trigger
ls -l /dev/rm_mcu                      # 重插拔后应存在
```

再把 `config/plugins/ReceiveDecoder.json` 和 `SendEncoder.json` 的 `device`
改为 `/dev/rm_mcu`，restart 生效。如果同一芯片（同 VID:PID）挂多个串口，
用 `udevadm info -a -n /dev/ttyACM0` 加 `ATTRS{serial}==` 或 `KERNELS==`
（USB 拓扑位置）进一步区分。

### 9.2 串口无数据

按序排查：

1. `dmesg | grep -i tty` / `ls -l /dev/ttyACM*` —— 设备是否枚举成功。
2. `systemctl status rm-autoaim` / journal —— 是否出现
   `[ReceiveDecoder] serial port opened`；没出现说明 device 路径或权限问题
   （当前用户是否在 `dialout` 组：`sudo usermod -aG dialout $USER`，需重登）。
3. 用 `cat /dev/ttyACM0`（先 `sudo systemctl stop rm-autoaim`）看是否收到
   0xA5 帧头字节流；没字节则查对端（裁判系统/主控）供电与接线。
4. 确认 `ReceiveDecoder.json` 与 `SendEncoder.json` 的 `baud` 都是 115200，
   `device` 指向同一个串口（或正确的收发两路）。

### 9.3 相机序列号不匹配

相机枚举失败时日志会提示序列号相关问题。`CameraManager.json` /
`RearCameraManager.json` 的 `serial_number` 必须与相机固件内序列号一致：

```bash
# 用 MVS 软件查看相机真实序列号（或看启动日志 Detected camera serial= 行），然后改：
# config/plugins/CameraManager.json      →  "serial_number": "<前相机SN>"
# 当前台架前相机为 DA9047663（车载正式前相机为 DA9066115，上车时连配置一起换回）
# config/plugins/RearCameraManager.json  →  "serial_number": "<后相机SN>"
```

快速验证：`timeout 8 ./output/app 2>&1 | grep -E "Detected camera|device not found"`——
前者列出实际枚举到的序列号，配置不匹配会出现 `device not found by serial ...，
retrying at 1 Hz`。

多相机同插时按序列号一一对应，避免拿到错误的相机句柄。

---

## 10. 关闭开机自启

```bash
sudo bash scripts/install_autostart.sh uninstall
```

等价于 `disable --now` + `stop` + 删除两个 unit 文件 + `daemon-reload`；
之后 `rm-autoaim` / `rm-bridge` 均不再自启、不再运行（手动前台跑不受影响）。
