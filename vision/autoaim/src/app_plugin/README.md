# app_plugin — 迁移插件约定

本目录承载 rm_vision 迁移链的全部业务插件。除框架原有约定（见根 README §3.3）
外，迁移插件必须遵守以下初始化与配置约定（对应迁移计划 G8/G13 错误契约，
依据 `src/core/app/runtime/main.cpp:155-166` 的裸 `while(true)` 调度线程——
任何异常逃逸都会 `std::terminate` 杀死整个 app）。

## 1. 插件初始化约定（错误契约）

1. **配置解析 + 校验放在 `declare()` 内**（主线程、线程启动前执行）：
   - 读取 `config/plugins/<REGISTER 名>.json`（见 §2），解析失败、字段缺失、
     取值非法（如空设备路径、负数曝光）直接抛异常——启动干净中止
     （`main.cpp` 在线程组启动前调用 declare，异常不会留下半初始化状态）。
   - 文件路径按**可执行文件相对**定位：`output/app` 运行时配置根为
     `<repo>/config/`（对齐 `main.cpp:179-181` 的
     `executable_dir.parent_path() / "config"` 写法）。
2. **驱动打开 / 模型装载放首次 `process()`**，且整体 `try/catch` 包裹：
   失败 → 限频 WARN（1 Hz，对齐 rm_serial_driver `reopenPort()` 的 1s 节奏）
   + 非阻塞重试状态机（串口用共享 `common/serial_port.hpp` 的 `update()`），
   `process()` 每轮必须返回，绝不在内部写阻塞重试循环。
3. **任何异常不得逃出 `process()`**——catch-all 后记录日志并返回。
4. **多实例插件的端点缓存必须用成员变量**，不得用函数级 `static`
   （根 README §3.3；front/rear 为不同子类实例，成员天然隔离）。

## 2. 参数文件约定

每个插件一份 JSON 参数文件，命名 = `REGISTER_PLUGIN` 注册名：

```text
config/plugins/
├── camera_info.yaml        # 前端相机内参（移植自 rm_vision_bringup）
├── camera_info_rear.yaml   # 后端相机内参（需上车核对，见文件头警示）
├── ReceiveDecoder.json     # 串口设备路径、波特率等
├── CameraManager.json      # 前端相机序列号/曝光/增益/ROI
├── RearCameraManager.json
├── ThunderDetector.json    # 模型路径（output/models/）、device、阈值
├── TrackerManager.json
├── PlannerControl.json
├── SendEncoder.json
└── ...
```

- 由 `src/core/utility/config_loader` 读取（支持 mtime 热重载，供曝光调优）。
- 模型路径统一指向构建期部署的 `output/models/`（顶层 CMake `deploy_models`
  目标从仓库内 `models/` 复制）。

## 3. Topic 常量

所有 Context topic 名使用 `src/app_plugin/include/plugin_topics.hpp` 的编译期
常量（单一事实来源）。**禁止**空 topic 或用配置文件改 topic——LatestBuffer
允许多 publisher 静默合并，接线错误必须靠编译期常量封堵。特别地：
后端检测结果（`nn_rear`）任何情况下不得被 TrackerManager 消费。

## 4. 共享工具

- `common/serial_port.{hpp,cpp}`：串口单一权威封装（115200 8N1 无流控一次
  配置、非阻塞读写、限频重连、USB 重枚举按路径重开）。ReceiveDecoder 用
  `Direction::Read`，SendEncoder 用 `Direction::Write`。
- `single_camera_manager/hikSDK/`：海康威视 SDK（amd64/arm64 双架构预编译库，
  原样复制自 rm_vision_ws，勿升级）。链接方式：`target_link_libraries(... hik_sdk_lib)`
  （由 `src/app_plugin/CMakeLists.txt` 按 `CMAKE_SYSTEM_PROCESSOR` 选架构导出）。

## 5. 构建依赖

OpenVINO（`/opt/intel/openvino_2025.4.0`，hint 已写入
`src/app_plugin/CMakeLists.txt`）、Ceres、OpenCV（core/imgproc/calib3d）、
本地引导的 Sophus（见 `docs/RUNTIME_ENV.md`）。
