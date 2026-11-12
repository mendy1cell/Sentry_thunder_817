# AutoAim_Thunder_826 交接文档

> 本文档是项目迁移与新基座交接的唯一权威入口。写于 2026-08-26，迁移当天，所有命令均已实际执行验证。
>
> **2026-08-27 更新**：gen1 NN chain retired 2026-08-27 (owner-approved, backups held);
> rollback anchor: tag gen1-baseline。本文 §4/§5 描述的 NNDetector/RearNNDetector/0526.onnx
> 链路与模型清单为迁移时点的历史记录——现网全部 profile 已切换 gen2
> ThunderDetector/RearThunderDetector（Infantry-v8n + Rune-v8n），操作指引以
> STARTUP.md/TUNING_GUIDE.md 为准。

---

## 1. 项目身份与血统

```
rm_vision (深圳大学 RP 战队开源体系)
  └─ RP-26AutoAim-Frame-main          ← 旧位置: /home/ben/VSG/reference/ (仍保留, 勿动)
       └─ AutoAim_Thunder_826          ← 本仓库, 新算法基座 (2026-08-26 迁移)
```

- **定位**：Thunder 新赛季自瞄准开发的起点基座。后续算法升级（单网络直出方案）在本仓库进行，旧仓库作为参照冻结保留。
- **git 历史**：完整保留（HEAD `4708776`），含全部提交历史。
- ⚠️ **git remote 指向旧仓库**（`private` → RP-26AutoAim-Frame-full.git，`public-fork` → RP-26AutoAim-Frame.git）。**在新仓库做开发后严禁直接 push 到这两个 remote**，会把 Thunder 的代码推进旧 frame 仓库。建议尽快建立 Thunder 自己的远端：
  ```bash
  git remote add thunder <你的新仓库地址>
  ```

## 2. 迁移记录（已完成的"换位置 bug 处理"）

**结论：本代码库设计上就是可重定位的**——运行时所有路径通过 `/proc/self/exe` 相对解析（`src/core/app/runtime/main.cpp:179-181`），插件配置加载用同一机制（`nn_detector.cpp:461` 的 `executableRoot()`），全部脚本用 `BASH_SOURCE` 自定位，顶层 CMake 100% 使用 `${CMAKE_SOURCE_DIR}` 相对路径。**源码零修改**。

会坏的只有"生成产物"，处理方式是排除 + 重建，已全部完成：

| 项目 | 处理 | 验证结果 |
|---|---|---|
| `build/`（旧 CMake 缓存含旧绝对路径） | 未复制，重新 configure | ✅ 新缓存 0 处旧路径 |
| `output/``（83M 构建产物） | 未复制，构建时再生 | ✅ app + 21 个 .so + 模型全部再生 |
| `ros_bridge/{build,install,log}`（colcon 硬编码旧路径） | 未复制，colcon 重建 | ✅ 2 包 18.4s，install/ 0 处旧路径 |
| `.codegraph`（符号链接，复制后必然悬空） | 未复制 | ✅ 无悬空链接 |
| `.cache/clangd`（旧路径索引） | 未复制 | ✅ |
| systemd 自启单元（安装时烧入绝对路径） | 检查：本机未安装 | ✅ 无残留（上车部署时见 §6 注意事项） |

**迁移后验证清单（全部通过）**：
- Release 全量构建：100% 通过
- ctest：**14/14 通过**（12.75s），含 EKF/UKF/编解码/检测器/集成测试
- `output/models/`：0526.onnx、mlp.onnx、yolox_rune 等全部由 `deploy_models` 目标自动部署
- HikSDK 动态库（libMvCameraControl.so 等）：POST_BUILD 自动拷贝到位，$ORIGIN rpath

## 3. 架构速览（数据流）

```
前相机 FrontCameraManager (海康SDK, 1440×800 ROI)
    │ topic: image_front (InputFrame: RGB Mat + ECSData + 时间戳)
    ▼
NNDetector ★神经网络★ OpenVINO 0526.onnx
    │ topic: nn_front (InputFrameWithNNResults: vector<NNArmorInfo>)
    ▼
RmTrackerManager  每装甲板 PnP(IPPE+refineYaw) → odom变换 → 12维 EKF/UKF
    │ topic: track (TrackResult)
    ▼
PlannerControl (fire_control_system)  目标选择 + 弹道 + 后相机盲跟(TargetSelector)
    │ topic: fire (FireResult)
    ▼
SendEncoder  0xA5 串口包 → 云台电控

后相机链路: RearNNDetector (image_rear → nn_rear，同一 0526.onnx)
大符链路:   模式切换后 NNDetector 内部改用 yolox_rune_3.6m.onnx + R标OTSU精修 + EKF/Ceres
经典链路:   ClassicDetector (CV灯条 + mlp.onnx 数字分类) —— 配置可切换的备选
```

**插件化**：所有环节是运行时可装卸的插件（配置于 `config/runtime_config.json` 的 `loading_plugin_list`），插件间通过 topic 总线通信（`src/communication`）。**这正是新算法升级的切入点——见 §7**。

## 4. 神经网络资产明细（实测张量形状）

模型文件在 `models/`，构建时自动部署到 `output/models/`。

### 主力：0526.onnx（4.36M，前后相机共用）
| 项 | 值 |
|---|---|
| 输入 | `[1,3,640,640]` NCHW，BGR→RGB，/255，plain resize（无 letterbox） |
| 输出 | `[1,25200,22]`（注意：代码注释写 8400，实际 25200 = 8400 格 × 3 anchor，解码遍历全部行，功能正确） |
| 22 通道含义 | `[0:8]` 4 角点坐标（**TL, BL, BR, TR** 顺序）+ `[8]` objectness(sigmoid, 阈值≥0.25) + `[9:13]` 4 颜色 + `[13:22]` 9 数字类别 |
| 后处理 | NMS 0.3 → 颜色过滤 → ROI 还原 → 几何一致性 → num_conf≥0.5 |

### 大符：yolox_rune_3.6m.onnx（3.6M）
`[1,3,480,480]` letterbox → `[1,4725,15]`：5 关键点偏移(10) + conf + 2颜色 + 2类别（激活/未激活）

### 经典链路数字分类：mlp.onnx（314K，仅 ClassicDetector 使用）
20×28 灰度二值化裁切 → `[1,9]` softmax≥0.8（1-5/outpost/guard/base/negative）

### 未使用（历史遗留，可清理）
`0708.onnx`（0526 同契约）、`opt-1208-001.onnx`（416×416→[1,3549,21]）、`yolox_rune.onnx`（旧版）

## 5. 构建与运行（全部实测验证过）

```bash
 # 主构建（依赖: OpenVINO 2025.4 @ /opt/intel/openvino_2025.4.0, OpenCV 4.6, Ceres 系统包）
cd /home/ben/VSG/AutoAim_Thunder_826
cmake -S . -B build -DCMAKE_BUILD_TYPE=Release
cmake --build build --parallel $(nproc)
ctest --test-dir build --output-on-failure     # 14/14

 # ROS 桥（需要 /opt/ros/jazzy）
cd ros_bridge && source /opt/ros/jazzy/setup.bash && colcon build

 # 运行（详见 docs/STARTUP.md）
bash scripts/use_profile.sh plugins     # 切换运行 profile
./output/app                            # 或 scripts/run_once.sh
```

**运行时 profile 机制**：`config/runtime_config.json` 的 `loading_plugin_list` 决定加载哪些插件，`scripts/use_profile.sh` 一键切换。
⚠️ **当前 profile 是 `debug_no_serial`（调试无串口模式），不是生产配置**——上车前记得切回 `plugins`。

**路径解析约定（重要，别破坏）**：可执行文件必须在 `<repo>/output/` 下（`output/app`），配置里的 `"output/models/0526.onnx"` 等字符串按可执行文件位置反推仓库根。**只要 `output/app` 还在仓库里，从任何 CWD 启动都能正确找到配置和模型。**

## 6. 注意事项 / 已知坑

1. **git remote 危险**（见 §1）——先建 Thunder 自己的远端再开发。
2. `git status` 里有 ~57 个 `.omo/run-continuation/ses_*.json`（1 个已跟踪修改 + 56 个未跟踪）——这是旧项目 AI 会话状态，随复制带过来的，与代码无关。清理方式：`git rm -r --cached .omo/run-continuation && rm -rf .omo/run-continuation`（可选）。
3. **上车部署**：`scripts/install_autostart.sh` 安装 systemd 单元时会把当时的绝对路径烧进 unit 文件。以后**每次移动仓库位置都必须重跑** `sudo bash scripts/install_autostart.sh install`（docs/STARTUP.md §3）。
4. OpenVINO 版本：CMake 里 3 处 hint 写死 `/opt/intel/openvino_2025.4.0`（`src/app_plugin/CMakeLists.txt:23-26` 等），换机器需改或用 `-Dopenvino_DIR` 覆盖。
5. Sophus 在 `third_party/` 本地引导构建（gitignored，本副本已含可用产物；若缺失按 docs/RUNTIME_ENV.md §2 重建）。
6. 前后相机配置：`config/plugins/camera_info.yaml` / `camera_info_rear.yaml`（内参 + ROI），换相机后要重新标定。

## 7. 新基座升级路线：单网络直出方案（下一阶段任务）

**目标**：用 `26_NNDeployment_Lib_and_Detection_Models-main`（`/home/ben/VSG/reference/` 下）的模型替换双层式旧链路，单网络直出全部信息。

### 新模型能力（已实测形状）
| 模型 | 输入 | 输出 | 说明 |
|---|---|---|---|
| Infantry-v8n-fp16-20260726 | `[1,3,480,640]` | `[1,21,6300]` = 4颜色 + 9类别 + 8角点 | YOLOv8n，**无bbox无objectness**，conf=类别最大分 |
| Rune-v8n-fp16-20260624 | `[1,3,480,640]` | `[1,18,6300]` = 3状态类 + 5关键点(x,y,conf) | 大符单网直出 |

**类别语义升级**（新模型 9 类是机器人种类，不是装甲板数字）：哨兵/英雄/工程/步兵3/步兵4/步兵5/前哨站/基地底/基地顶 —— 比现在多了基地顶底区分与显式哨兵类，对火控优先级是增益。

### 集成策略（利用插件架构，改动面收敛）
- **只改** `NNDetector` / `RearNNDetector` 插件内部：把 `OpenVINODetector + decodeProposals` 换成新库的 deployment 类，输出适配到现有 `NNArmorInfo`（pts/color/num/conf）契约 → **下游 Tracker/PnP/火控/串口零改动**
- **加一个类别映射 shim**：机器人种类 → 装甲板数字（TrackerManager 匹配与火控优先级表需要）
- **A/B 开关**：新写一个 `ThunderDetector` 插件与旧 `NNDetector` 并存，`loading_plugin_list` 一键切换，同帧对比验证后切换默认
- 大符可顺势换 Rune-v8n（同库同 API）

### 必须处理的坑（按优先级）
1. **类别语义映射**（最大坑）：Tracker 的装甲板匹配逻辑吃的是数字，需要映射层
2. **阈值体系重建**：无 objectness，`sigmoid(obj)≥0.25 + num_conf≥0.5` 双阈值不适用，重新标定
3. **预处理严格按新库**：480×640 非方形输入，不能沿用 plain-resize 640
4. **OpenVINO IR 版本兼容**：新库 IR 与本机 2025.4 的兼容性需验证，不通就用 ONNX 重转
5. **上车前实测延迟与精度**（新库 example 可直接跑），并核实新库 LICENSE
6. 回归场景：远距离小装甲、反陀螺、基地顶底、前后相机盲跟

### 新库自带的增益（直接继承）
白色装甲 5 帧时域滤波（IoU>0.3 同类）、紫色剔除、输出形状自动分发后处理（V5/V8/大符/雷达同一套 API）、TensorRT 后端路径（未来上 Jetson 可用）。

## 8. 文档地图

| 文档 | 内容 |
|---|---|
| `docs/STARTUP.md` | 启动流程、profile 切换、上车自启 |
| `docs/RUNTIME_ENV.md` | 依赖环境、Sophus 引导、OpenVINO 安装 |
| `docs/MIGRATION_NOTES.md` | rm_vision → frame 移植的设计决策 |
| `docs/BRIDGE_SPEC.md` | ROS 桥协议 |
| `docs/TUNING_GUIDE.md` | 调参指南 |
| `README.md` | 项目总览 |
| `.omo/plans/rm-vision-to-autoaim-frame.md` | 原迁移的深度规划文档（架构细节宝库，旧会话状态，仅供参考） |
