# 运行时环境说明（RUNTIME_ENV）

迁移自 rm_vision_ws 的构建与运行环境要求。构建命令、OpenVINO GPU 运行时依赖、
无设备冒烟前置。

## 1. 构建依赖

| 依赖 | 版本/位置 | 说明 |
|---|---|---|
| OpenVINO | 2025.4.0，`/opt/intel/openvino_2025.4.0` | NN 推理（ThunderDetector / rune 链）。hint 已写在 `src/app_plugin/CMakeLists.txt`（`set(openvino_DIR ...)` 兜底），可用 `-Dopenvino_DIR=<路径>` 或 `CMAKE_PREFIX_PATH` 覆盖 |
| Ceres | 系统安装（libceres.so 2.2） | rune 正弦拟合 |
| OpenCV | 4.6.0（系统） | core / imgproc / calib3d |
| Eigen3 / glog / GTest | 系统安装 | 框架既有依赖 / ctest |
| Sophus | **本地引导**，`third_party/sophus-install` | 见 §2，不入库、不装系统 |

## 2. Sophus 本地引导（一次性，新 clone 后执行）

Sophus 以 header-only 形式安装到仓库本地前缀 `third_party/sophus-install`
（源码克隆 `third_party/Sophus-src` 与安装产物均已加入 `.gitignore`）。
顶层 `CMakeLists.txt` 会在 `add_subdirectory` 前把它追加进 `CMAKE_PREFIX_PATH`，
因此常规构建命令**无需**任何额外 `-D` 参数：

```bash
git clone --depth 1 -b 1.22.10 https://github.com/strasdat/Sophus third_party/Sophus-src
cmake -S third_party/Sophus-src -B /tmp/sophus-build \
    -DCMAKE_BUILD_TYPE=Release -DBUILD_SOPHUS_TESTS=OFF -DBUILD_SOPHUS_EXAMPLES=OFF \
    -DCMAKE_INSTALL_PREFIX="$PWD/third_party/sophus-install"
cmake --build /tmp/sophus-build --parallel
cmake --install /tmp/sophus-build
```

（上游 tag 实名为 `1.22.10`，即计划文档中 "v22.10.1" 对应版本。）

## 3. 构建与测试

```bash
cmake -S . -B build -DCMAKE_BUILD_TYPE=Release
cmake --build build --parallel 2
ctest --test-dir build --output-on-failure
```

- 构建会把仓库内 `models/` 的模型资产部署到 `output/models/`（`deploy_models`
  目标，随 ALL 构建）。
- 测试源约定：`tests/*_test.cpp`，每个文件一个 ctest 用例
  （`tests/CMakeLists.txt` 的 GLOB `CONFIGURE_DEPENDS` 自动发现）。

## 4. OpenVINO GPU 运行时依赖（生产配置）

生产参数（对齐 rm_vision `node_params.yaml` 的 `device_type: GPU`）使用
`device=GPU` 推理。**GPU 推理是运行时依赖，不只是构建期**——目标机器必须安装：

- Intel 核显（iGPU）驱动；
- OpenCL™ 运行时（compute-runtime / NEO，Ubuntu 上通常为
  `intel-opencl-icd` 与 `clinfo` 可验证）；
- OpenVINO GPU 插件所需的用户态组件随 OpenVINO 发行包自带。

验证：`clinfo` 应列出 Intel 设备；插件侧若 GPU 装载失败必须 WARN 回退 CPU
（见 `src/app_plugin/README.md` 错误契约），但生产帧率只有 GPU 可达。

## 5. 无设备冒烟前置（socat）

无真实串口时用 socat 建虚拟串口对做冒烟 / 协议链路验证：

```bash
socat -d -d pty,raw,echo=0 pty,raw,echo=0
# 输出两个 /dev/pts/N；一端喂罐头包，另一端写进插件 JSON 的 device 路径
```

- 本机需安装 `socat`；
- `scripts/smoke.sh`（装配任务提供）会封装上述步骤；
- 无任何串口设备时 `timeout 10 ./output/app` 应优雅降级：仅限频 WARN，无
  FATAL / 异常退出。

## 6. HikSDK

`src/app_plugin/single_camera_manager/hikSDK/`（入库的运行必需资产）：
`include/` + `lib/{amd64,arm64}`，构建时按 `CMAKE_SYSTEM_PROCESSOR` 自动选
架构并经 INTERFACE 目标 `hik_sdk_lib` 链接。运行时如遇 USB 传输库加载问题，
确认 `libMvUsb3vTL.so` 所在目录可达（同目录其余 `.so` 为其依赖）。
