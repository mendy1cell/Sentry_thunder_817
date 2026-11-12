# Gen-2 检测模型升级前置完成报告（UPGRADE PREP）

> 写于 2026-08-26。本文档记录单网络直出方案升级前的全部前置操作完成态，以及后续实施的精确入口清单。
> 背景与升级动机见 `docs/HANDOVER.md` §7。
>
> **2026-08-27 更新**：gen1 NN chain retired 2026-08-27 (owner-approved, backups held);
> rollback anchor: tag gen1-baseline。本文引用的 NNDetector.cpp/RearNNDetector.cpp 等
> gen1 入口清单为升级规划时点的历史记录，对应文件已随 gen1 退役删除；gen2 现网
> 入口为 ThunderDetector.cpp/RearThunderDetector.cpp。

## 1. 前置操作完成态（全部已执行验证）

### 1.1 git 治理与隐私

| 项 | 状态 | 说明 |
|---|---|---|
| 危险远端处置 | ✅ | `public-fork`（公开仓库）已删除；原 `private` 改名 `legacy-frame`，push URL 已废掉（`no-push-to-legacy-frame`），仅保留 fetch 作参照。**此后任何 push 都不可能落进旧 frame 仓库** |
| 私有远端 | ✅ | `origin` → `https://github.com/mendy1cell/AutoAim_Thunder_826.git`，**private=true 已核实**。`main` 与 `gen1-baseline` tag 已推送 |
| 基线冻结 | ✅ | 注释 tag `gen1-baseline`（含验证记录与回滚语义），A/B 验证失败时回滚目标 |
| 升级分支 | ✅ | `feat/gen2-single-net-detector`（自 main 分出），所有 gen-2 改动在此分支进行 |
| 仓库卫生 | ✅ | `.codegraph`（本机符号链接）与 `.omo/run-continuation/`（agent 会话状态）已取消跟踪并加入 .gitignore，磁盘文件保留 |

### 1.2 资产进场

| 项 | 状态 | 说明 |
|---|---|---|
| 新部署库 | ✅ | `26_NNDeployment_Lib_and_Detection_Models-main` 的 `src/core/algorithm/NNdeployment` 已 vendor 到 `third_party/NNdeployment/`（228K，含其 LICENSE-MIT、gitcommit 快照、上游项目 README）。**尚未接入 CMake 构建**（属实施阶段） |
| Infantry 模型 | ✅ | `models/Infantry-v8n-fp16-20260726-D1.8w-B16.onnx`（6.4M）。`deploy_models` 目标会自动部署到 `output/models/` |
| Rune 模型 | ✅ | `models/Rune-v8n-fp16-20260624.onnx`（11.7M） |
| 上游来源 | — | `/home/ben/VSG/reference/26_NNDeployment_Lib_and_Detection_Models-main/`（冻结参照，勿动） |

### 1.3 兼容性预检（HANDOVER 坑4 → 已解除）

本机 OpenVINO 2025.4（`py-ov 2025.4.0-20398`）直接加载两个 ONNX：

| 模型 | read | compile GPU | compile CPU | 实测形状 |
|---|---|---|---|---|
| Infantry-v8n | 0.02s | ✅ 5.9s | ✅ 0.16s | `[1,3,480,640]` → `output0 [1,21,6300]` f32 |
| Rune-v8n | 0.02s | ✅ 2.6s | ✅ 0.11s | `[1,3,480,640]` → `output0 [1,18,6300]` f32 |

与 HANDOVER §7 记载一致。当前 `NNDetector.json` 的 `"device": "GPU"` 路径可直接复用，无需 ONNX 重转 IR。

### 1.4 基线验证（打 tag 前置条件）

- Release 增量构建 100%，ctest **14/14 全绿**（`receive_decoder_test` 在全量并行下有偶发 flake 前科，隔离重跑 8/8 过，与本次改动无关）。

## 2. 实施入口清单（精确到文件与行号）

### 2.1 保持不变的契约（红线）

- **`NNArmorInfo`**：`src/core/app/interface/type/InputFrameWithNNResults.hpp:14-26`（`end_points` 全图坐标 4×Point2d / `size` 0小1大 / `num` 为 `kArmorNames` 下标 / `nn_color` Blue/Red/White）。下游 `tracker_manager/armor_solver.hpp`、`fire_control_system/PlannerControl.cpp` 只见此结构。
- topic 常量：`src/app_plugin/include/plugin_topics.hpp`（`kNnRear` 永不被 tracker 消费，line 11）。

### 2.2 新插件 ThunderDetector（A/B 并存策略）

| 改动点 | 位置 | 内容 |
|---|---|---|
| 插件实现 | `src/app_plugin/detector/`（新文件，参照 `NNDetector.cpp` 骨架） | `REGISTER_PLUGIN("ThunderDetector", ...)`，内部走新库 `deploy` API，输出适配 `NNArmorInfo` |
| 新库接入 | `src/app_plugin/detector/CMakeLists.txt`（现 target `NNdetect_lib`，line 11）或新 target | `add_subdirectory(third_party/NNdeployment)`，链接其库；OpenVINO hint 在 `src/app_plugin/CMakeLists.txt:23-26` |
| 配置 | `config/plugins/ThunderDetector.json`（新建，镜像 `NNDetector.json` 键） | `model_path: output/models/Infantry-v8n-fp16-20260726-D1.8w-B16.onnx`；大符 `Rune-v8n-fp16-20260624.onnx` |
| 运行时切换 | `config/runtime_config.json` 各 profile 的 `loading_plugin_list` + `scripts/use_profile.sh` | 新 profile / 替换 `NNDetector` 条目即可 A/B，`library` 指向新 .so |
| 路径解析 | 复用 `nndet::executableRoot()`（`nn_detector.cpp:461`） | 保持 `output/app` 在 repo 内即可任意 CWD 启动 |

### 2.3 旧链路参照（gen1 实现细节）

- 前相机插件：`src/app_plugin/detector/src/NNDetector.cpp`（`declare()` 44-126 / 模型加载 128-163 / 大符分支 `process()` 236 / 注册 336）
- 后相机插件：`RearNNDetector.cpp`（22 行子类，仅换 topic+config+`hasRuneBranch()=false`，头文件 `NNDetector.hpp:97-108`）
- 旧 OpenVINO 核心：`nn_detector.hpp/.cpp`（`OpenVINODetector` 218/395、`decodeProposals` 73、`packArmorInfos` 160）——升级后整套可退役
- 大符旧链路：`nn_rune_detector.cpp`（`RuneDetectorCore` 388）——Rune-v8n 直出后退役
- 模型部署：根 `CMakeLists.txt:40-51` `deploy_models` 目标

### 2.4 新库 API 快速索引（vendored 源内）

- 统一入口：`third_party/NNdeployment/interface/network_deployment_interface.{hpp,cpp}`
- OpenVINO 后端：`inc/inference/network_deployment_openvino.hpp`（TensorRT 后端 `network_deployment_tensorrt.hpp` 备用）
- 后处理分发：`inc/postprocess/network_postprocess.hpp`（V5/V8/大符按输出形状自动分发——库自带增益，见 HANDOVER §7 末）
- 上游示例插件（未 vendor，在 reference 库 `src/app_plugin/detector/`）：`DetectorRuntime.{hpp,cpp}` 是最佳接入参考，`config/detect.json` 是阈值/类别配置范例，`tests/main_test_speed.cpp`、`main_test_rune.cpp` 可直接跑延迟基准

## 3. 实施阶段必须处理的坑（继承 HANDOVER §7，状态更新）

1. **类别语义映射**（最大坑，未解除）：新模型 9 类是机器人种类（哨兵/英雄/工程/步兵3/4/5/前哨站/基地底/基地顶），Tracker 匹配与火控优先级吃装甲板数字 → 需要 robot-type→armor-num 映射 shim（注意基地顶/底区分与显式哨兵类是增益）。
2. **阈值体系重建**（未解除）：无 objectness，`sigmoid(obj)≥0.25 + num_conf≥0.5` 双阈值不适用；新库后处理默认阈值 + `detect.json` 范例为起点，需实弹标定。
3. **预处理严格按新库**（未解除）：`[1,3,480,640]` 非方形，禁沿用 plain-resize 640；以 vendored `src/preprocess/network_preprocess.cpp` 为准。
4. ~~OpenVINO IR 兼容性~~ → **已解除**（见 §1.3，ONNX 直接编译通过）。
5. 上车前实测延迟与精度（未做，属实施阶段；上游 `tests/main_test_speed.cpp` 可直接用）。
6. 回归场景清单：远距离小装甲、反陀螺、基地顶底、前后相机盲跟。

## 4. 建议实施顺序

1. CMake 接入 `third_party/NNdeployment`（独立编译通过，不动现有 target）
2. `ThunderDetector` 插件最小闭环（前相机，armor 路径，固定阈值）
3. 类别映射 shim + 阈值初标
4. profile 加 A/B 条目，同帧对比（foxglove 可视化已有，commit ee00ff8）
5. 大符 Rune-v8n 路径 + 后相机 RearThunderDetector
6. 延迟/精度实测 → 切默认 → gen1 检测代码退役（保留 `gen1-baseline` tag 可回滚）
