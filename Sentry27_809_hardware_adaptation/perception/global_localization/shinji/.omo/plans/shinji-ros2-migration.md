# shinji 全局定位系统改造计划

## 一、目标与约束

| 维度 | 要求 |
|---|---|
| 场景 | 12m x 10m 直角 S 型廊道（全转角、无弧度） |
| 启动方式 | 任意位置、任意姿态冷启动（无先验位姿） |
| 动态环境 | 启动时周边有同高度移动机器人，需过滤 |
| 速度 | 单次 query < 1s（目标 < 700ms） |
| 代码复杂度 | 尽量简洁，可接受一定风险（不加多假设机制） |
| ROS 版本 | ROS2 Jazzy Jalisco（Ubuntu 24.04 LTS） |
| LiDAR | Livox Mid-360（10Hz 经典帧率，最高 20Hz） |
| 后续 | SuperLIO 接入（只改 config，不改代码） |

### 核心算法选择（已确认）

保留 TEASER++（粗配准）+ small_gicp GICP（精配准）的 coarse-to-fine pipeline。
理由：任意位姿启动需要全局配准，TEASER++ 原生支持；动态污染 TEASER++ 天生抗离群点。

## 二、技术栈变更

### ROS 层迁移

| 组件 | ROS1（现在） | ROS2 Jazzy |
|---|---|---|
| 构建系统 | catkin | ament_cmake |
| package.xml | format 2 | format 3 |
| 节点模型 | nodelet | rclcpp_components |
| 消息类型 | sensor_msgs::PointCloud2 | sensor_msgs::msg::PointCloud2 |
| 服务类型 | std_srvs::Empty | std_srvs::srv::Empty |
| TF 时钟 | ros::Time | rclcpp::Clock / tf2::TimePoint |
| Launch | XML .launch | Python .launch.py |
| QoS | 无 | SensorDataQoS（点云用 best_effort） |
| 点云转换 | pcl::fromROSMsg | pcl::fromROSMsg（兼容） |

### 算法层（不变）

- teaserpp (TEASER++) — 粗配准
- small_gicp — 精配准
- PCL / Eigen3 / Boost / spdlog / OpenMP
- ankerl::unordered_dense / nlohmann::json
- preprocess 工具（离线生成 3 份地图）

### 关键架构洞察

核心算法层 7 个文件完全 ROS 无关（config_server / globalmap_server / matching_cost_evaluater / shinji / utility / voxelset / logging），迁移零成本。只有 shinji_node.cpp + 构建文件 + launch 需要 ROS2 改写。

## 三、项目结构（ROS2 最终形态）

```
shinji/
├── CMakeLists.txt                         改：ament_cmake 重写
├── package.xml                            改：format 3
├── shinji_components.xml                  新增：rclcpp_components 插件注册
├── config/
│   └── config.json                        改：参数调优 + 新增配置段
├── include/shinji/
│   ├── config_server.hpp                  不变（ROS 无关）
│   ├── globalmap_server.hpp               不变（ROS 无关）
│   ├── logging.hpp                        不变（ROS 无关）
│   ├── matching_cost_evaluater.hpp        不变（ROS 无关）
│   ├── utility.hpp                        不变（ROS 无关）
│   ├── voxelset.hpp                       不变（ROS 无关）
│   ├── shinji.hpp                         改：加 static_extractor_ 成员
│   ├── static_point_extractor.hpp         新增
│   └── shinji_node.hpp                    改：原 shinji_nodelet.hpp，ROS2 改写
├── src/
│   ├── config_server.cpp                  不变
│   ├── globalmap_server.cpp               不变
│   ├── logging.cpp                        不变
│   ├── matching_cost_evaluater.cpp        不变
│   ├── utility.cpp                        不变
│   ├── shinji.cpp                         改：重构 query()
│   ├── static_point_extractor.cpp         新增
│   └── shinji_node.cpp                    改：原 shinji_nodelet.cpp，ROS2 改写
├── launch/
│   └── shinji.launch.py                   新增：Python launch
├── thirdparty/
│   ├── teaserpp/                          不变
│   ├── small_gicp/                        不变
│   ├── ankerl/                            不变
│   ├── nlohmann/                          不变
│   └── preprocess/                        不变
└── PROGRESS.md                            新增：阶段记录（本地）
```

文件统计：
- 新增：5 个（static_point_extractor.hpp/.cpp、shinji_components.xml、shinji.launch.py、PROGRESS.md）
- 修改：5 个（CMakeLists.txt、package.xml、shinji.hpp、shinji.cpp、shinji_node.cpp + config.json）
- 不变：12 个

## 四、分阶段实施计划

### Phase 1：ROS2 工程骨架

目标：在 Jazzy 下编译通过，节点能启动、能响应 service call。

任务：

1.1 改写 package.xml → format 3，buildtool 改 ament_cmake，依赖改 rclcpp / rclcpp_components / tf2_ros / pcl_conversions / std_srvs / sensor_msgs / geometry_msgs

1.2 改写 CMakeLists.txt → ament_cmake 风格
  - 分两个 target：shinji_core（纯算法库，ROS 无关）和 shinji_node（ROS2 component）
  - shinji_core 链接 TEASER_LIBRARIES / small_gicp / PCL / Eigen3 / Boost / spdlog / OpenMP
  - shinji_node 链接 shinji_core + rclcpp + tf2_ros
  - rclcpp_components_register_node 注册 component
  - install config / launch 到 share 目录

1.3 新建 shinji_components.xml → 注册 shinji::ShinjiNode 为 component

1.4 改写 shinji_nodelet.cpp → shinji_node.cpp（核心迁移）
  - class ShinjiNodelet : public nodelet::Nodelet → class ShinjiNode : public rclcpp::Node
  - ros::Subscriber → rclcpp::Subscription<sensor_msgs::msg::PointCloud2>
  - ros::ServiceServer → rclcpp::Service<std_srvs::srv::Empty>
  - ros::Publisher → rclcpp::Publisher<geometry_msgs::msg::TransformStamped>
  - TF2 API：tf_buffer 用 rclcpp::Clock，lookupTransform 用 tf2::TimePoint
  - TransformBroadcaster 构造需传 this（rclcpp::Node*）
  - TF 广播线程：ROS2 的 TransformBroadcaster 内部异步，可简化线程逻辑
  - PLUGINLIB_EXPORT_CLASS → RCLCPP_COMPONENTS_REGISTER_NODE
  - 回调签名：ConstPtr → SharedPtr
  - 参数读取：pnh.param → this->declare_parameter + this->get_parameter（或保留 JSON config 方式）

1.5 新建 launch/shinji.launch.py → ComposableNodeContainer + ComposableNode

1.6 验证编译：colcon build --packages-select shinji

验证标准：
- [ ] colcon build 零错误
- [ ] ros2 launch shinji shinji.launch.py 节点启动无崩溃
- [ ] ros2 service call /shinji/query std_srvs/srv/Empty 有响应（即使返回失败也行，验证通信链路）

### Phase 2：核心算法移植

目标：算法库在 ROS2 下完整运行，能加载地图、收点云、做一次定位。

任务：

2.1 验证 thirdparty 编译
  - 重点：teaserpp 在 GCC 13/14 + Ubuntu 24.04 下能否编过
  - teaserpp 依赖 PMC (parallel maximum clique)，可能有兼容性问题
  - 预案：固定 PMC 子模块版本 / 应用 patch

2.2 验证 shinji_core 库链接
  - TEASER_LIBRARIES 路径在 ament_cmake 下正确
  - small_gicp 头文件路径正确

2.3 加载 3 份地图 PCD（origin + filtered + features）
  - 验证 GlobalmapServer 正常加载
  - 日志显示 "TEASER Initialized" + "GICP Initialized"

2.4 点云订阅 + insert_frame
  - 验证 Subscription 回调触发
  - 验证 CircularBuffer 累积

2.5 service call → TEASER++ + GICP 端到端
  - 完整 pipeline 跑通一次
  - 日志输出 Trans / Quat / Error / Inlier

2.6 发布 /shinji/result TransformStamped
  - 验证 Publisher 正常发布
  - 验证 TF 广播（如果 publish_map2odom_tf=true）

验证标准：
- [ ] 地图加载成功（日志确认初始化完成）
- [ ] 点云累积正常（buffer 非空）
- [ ] service call 跑完一次定位，输出位姿
- [ ] 结果 topic 有数据发布

### Phase 3：新增 StaticPointExtractor + query 重构

目标：加入时序体素滤波，解决动态机器人污染；简化 query() 流程。

任务：

3.1 实现 static_point_extractor.hpp / .cpp
  - 时序体素投票：统计每个体素在多少帧中出现
  - 坐标统一：用首帧 pose 作基准，所有帧变换到基准坐标系
  - 持久性过滤：保留 frame_count >= min_frame_count 的体素
  - 输出每个保留体素的平均点
  - 复用 Vector3iHash + ankerl::unordered_dense
  - 零新依赖

3.2 Shinji 类加 static_extractor_ 成员
  - shinji.hpp 加 std::unique_ptr<StaticPointExtractor> static_extractor_
  - initialize() 里构造

3.3 config_server 加 static_extractor 配置段
  - struct StaticExtractorConfig { bool enable; int min_frame_count; double voxel_resolution; }
  - config.json 加对应字段
  - JSON 解析（nlohmann/json）

3.4 重构 query()
  - 取最近 max(teaser.source_frames, gicp.source_frames) 帧，一次取出
  - StaticPointExtractor::extract(frames) → 统一坐标系 + 去动态
  - CropBox 高度过滤
  - voxelgrid_sampling(0.4m) → coarse_align (TEASER++) → initial_guess
  - voxelgrid_sampling(0.05m) → fine_align (GICP) → final pose
  - 删除 guess_verify 调用路径（config 关闭即可，代码可保留但不走）
  - 删除两次累积的冗余逻辑

3.5 关闭 guess_verify
  - config initial_guess.enable = false

StaticPointExtractor 接口：

```cpp
namespace shinji {

struct StaticExtractorConfig {
    bool   enable;
    int    min_frame_count;     // 持久性阈值（如 N*0.6）
    double voxel_resolution;    // 时序体素大小（如 0.15m）
};

class StaticPointExtractor {
public:
    explicit StaticPointExtractor(const StaticExtractorConfig& cfg);

    // 输入：最近 N 帧（各自带 pose）
    // 输出：统一坐标系下的静态点云
    pcl::PointCloud<PointT>::Ptr extract(const std::vector<AlignFrame>& frames);

private:
    StaticExtractorConfig cfg_;
};

}  // namespace shinji
```

改造后 query() 流程：

```
1. 取最近 max(teaser.source_frames, gicp.source_frames) 帧
2. [新增] StaticPointExtractor::extract(frames) → 统一坐标系 + 去动态
3. [新增] CropBox 高度过滤
4. voxelgrid_sampling(teaser.voxel_resolution) → coarse_align (TEASER++) → initial_guess
5. voxelgrid_sampling(gicp.voxel_resolution) → fine_align (GICP) → final pose
6. 发布结果
```

验证标准：
- [ ] 有动态物体时，滤波后点数显著减少（日志对比 before/after size）
- [ ] 无动态物体时，滤波后点数变化 < 10%
- [ ] 有其他机器人时定位成功率不下降
- [ ] query() 代码行数比原来少（目标 < 80 行）

### Phase 4：参数调优

目标：适配 12x10m 廊道场景，达到速度要求。

任务：

4.1 调 TEASER 参数
  - voxel_resolution: 0.8 → 0.4（小场景更细）
  - max_correspondence_distance: 0.8 → 0.5
  - noise_bound: 0.5 → 0.3
  - source_frames: 6 → 4
  - inlier_fraction_threshold: 0.5 → 0.4

4.2 调 GICP 参数
  - source_frames: 8 → 5
  - inlier_fraction_threshold: 0.8 → 0.7

4.3 调 FPFH 参数
  - normal_estimation_radius: 1.0 → 0.5
  - search_radius: 2.0 → 1.0

4.4 调 StaticPointExtractor 参数
  - min_frame_count: 5（N=8 帧时）
  - voxel_resolution: 0.15

4.5 设定 CropBox（以后再精调）
  - enable: true
  - min_z: 0.1, max_z: 2.0

4.6 其他
  - circular_buffer_capacity: 10 → 8
  - centered: false
  - transformation_needed: true
  - initial_guess.enable: false

验证标准：
- [ ] 单次 query < 1s（目标 < 700ms）
- [ ] 定位成功率 > 85%

### Phase 5：集成测试

目标：端到端验证。

任务：

5.1 录制真实场景 bag（S 型廊道 + 其他机器人启动）
5.2 ros2 bag play 回放，验证完整流程
5.3 SuperLIO config 配置测试（不改代码，只改 frame/topic 名）
5.4 参数精调至满意

验证标准：
- [ ] 端到端定位成功
- [ ] 动态机器人不影响定位
- [ ] SuperLIO config 切换可用（只改 config.json）

## 五、ROS2 关键代码迁移对照

### shinji_node.cpp 核心改写

| ROS1 | ROS2 Jazzy |
|---|---|
| #include <ros/ros.h> | #include <rclcpp/rclcpp.hpp> |
| #include <nodelet/nodelet.h> | rclcpp_components 注册宏 |
| #include <std_srvs/Empty.h> | #include <std_srvs/srv/empty.hpp> |
| #include <sensor_msgs/PointCloud2.h> | #include <sensor_msgs/msg/point_cloud2.hpp> |
| #include <geometry_msgs/TransformStamped.h> | #include <geometry_msgs/msg/transform_stamped.hpp> |
| class ShinjiNodelet : public nodelet::Nodelet | class ShinjiNode : public rclcpp::Node |
| void onInit() override | 构造函数 ShinjiNode() : rclcpp::Node("shinji") |
| pnh.subscribe(topic, 5, cb, this) | this->create_subscription<MsgT>(topic, QoS, cb) |
| pnh.advertiseService(...) | this->create_service<SrvT>(...) |
| pnh.advertise<MsgT>(...) | this->create_publisher<MsgT>(...) |
| sensor_msgs::PointCloud2::ConstPtr | sensor_msgs::msg::PointCloud2::SharedPtr |
| tf_buffer.lookupTransform(..., ros::Time, ros::Duration) | tf_buffer.lookupTransform(..., tf2::TimePoint, rclcpp::Duration) |
| TransformBroadcaster tf_broadcaster | TransformBroadcaster tf_broadcaster(this) |
| PLUGINLIB_EXPORT_CLASS(...) | RCLCPP_COMPONENTS_REGISTER_NODE(...) |
| pcl::fromROSMsg(*msg, *cloud) | pcl::fromROSMsg(*msg, *cloud)（兼容） |

### package.xml（format 3）

```xml
<?xml version="1.0"?>
<package format="3">
  <name>shinji</name>
  <version>1.0.0</version>
  <description>Global Localization</description>
  <maintainer email="you@email.com">Maintainer</maintainer>
  <license>GPL-3.0</license>
  <buildtool_depend>ament_cmake</buildtool_depend>
  <depend>rclcpp</depend>
  <depend>rclcpp_components</depend>
  <depend>tf2_ros</depend>
  <depend>pcl_conversions</depend>
  <depend>std_srvs</depend>
  <depend>sensor_msgs</depend>
  <depend>geometry_msgs</depend>
  <export>
    <build_type>ament_cmake</build_type>
  </export>
</package>
```

### CMakeLists.txt 结构（ament_cmake）

```cmake
cmake_minimum_required(VERSION 3.8)
project(shinji VERSION 1.0.0 LANGUAGES CXX)

set(CMAKE_CXX_STANDARD 17)

# find_package: ament_cmake, rclcpp, rclcpp_components, tf2_ros, PCL, Eigen3, Boost, spdlog, OpenMP

# shinji_core: 纯算法库（ROS 无关）
add_library(shinji_core SHARED
  src/config_server.cpp
  src/globalmap_server.cpp
  src/logging.cpp
  src/matching_cost_evaluater.cpp
  src/shinji.cpp
  src/static_point_extractor.cpp
  src/utility.cpp
)

# shinji_node: ROS2 component
add_library(shinji_node SHARED src/shinji_node.cpp)
target_link_libraries(shinji_node shinji_core)
rclcpp_components_register_node(shinji_node
  PLUGIN "shinji::ShinjiNode"
  EXECUTABLE shinji_node_exe
)

install(TARGETS shinji_core shinji_node
  ARCHIVE DESTINATION lib
  LIBRARY DESTINATION lib
  RUNTIME DESTINATION bin
)
install(DIRECTORY include/ DESTINATION include)
install(DIRECTORY config/ DESTINATION share/shinji/config)
install(DIRECTORY launch/ DESTINATION share/shinji/launch)

ament_package()
```

### shinji.launch.py

```python
from launch import LaunchDescription
from launch_ros.actions import ComposableNodeContainer
from launch_ros.descriptions import ComposableNode
from ament_index_python.packages import get_package_share_directory
import os

def generate_launch_description():
    config_file = os.path.join(
        get_package_share_directory('shinji'), 'config', 'config.json')
    return LaunchDescription([
        ComposableNodeContainer(
            name='shinji_container',
            namespace='',
            package='rclcpp_components',
            executable='component_container',
            composable_node_descriptions=[
                ComposableNode(
                    package='shinji',
                    plugin='shinji::ShinjiNode',
                    name='shinji',
                    parameters=[{'config_file': config_file}],
                ),
            ],
            output='screen',
        ),
    ])
```

## 六、风险与缓解

| 风险 | 概率 | 影响 | 缓解 |
|---|---|---|---|
| teaserpp 在 Jazzy(GCC 14) 下编译失败 | 中 | 高 | PMC 库可能不兼容；预案：固定 PMC 子模块版本 / 应用 patch / 用兼容分支 |
| small_gicp API 变化 | 低 | 中 | small_gicp 维护活跃，大概率正常 |
| tf2 ROS2 API 时间戳转换错误 | 中 | 中 | ROS2 Time 是 sec+nanosec 分离结构，TF 查询要正确转换 |
| TEASER++ 对称歧义 | 中 | 中 | S 型对称段有限，可接受风险；后续可加 ambiguity check |
| 时序滤波在机器人快速移动时失效 | 低 | 中 | Mid-360 的 /cloud_registered 已运动补偿；接 SuperLIO 后 pose 更准 |
| config 文件路径在 ROS2 install 后找不到 | 中 | 中 | 用 ament_index_python 的 get_package_share_directory 定位 |

## 七、验证矩阵

| 阶段 | 验证方法 | 通过标准 |
|---|---|---|
| Phase 1 | colcon build + ros2 launch | 编译通过、节点启动 |
| Phase 2 | service call + 日志 | 定位输出位姿 |
| Phase 3 | 有/无动态点对比测试 | 滤波有效、不误删静态点 |
| Phase 4 | 计时 + 成功率统计 | <1s / >85% |
| Phase 5 | bag 回放 + 真机测试 | 端到端可用 |

## 八、工时估算

| 阶段 | 估算 | 说明 |
|---|---|---|
| Phase 1 | 0.5-1 天 | ROS API 改写是体力活 |
| Phase 2 | 0.5-1 天 | 主要是 teaserpp 编译问题排查 |
| Phase 3 | 1 天 | StaticPointExtractor 实现 + query 重构 |
| Phase 4 | 0.5-1 天 | 参数调试需要实机数据 |
| Phase 5 | 1 天 | bag 录制 + 端到端测试 |
| 总计 | 3.5-5 天 | |

## 九、git 纪律

1. 改造前：git commit 当前状态作为 baseline
2. 每个 Phase 完成后：git commit + 更新 PROGRESS.md
3. commit message 格式：`[Phase N] 描述`
4. PROGRESS.md 记录每个阶段的：改动文件、验证结果、已知问题

## 十、决策记录

| 决策项 | 结论 | 理由 |
|---|---|---|
| 核心算法 | 保留 TEASER++ + GICP | 任意位姿启动需要全局配准 |
| 动态过滤 | 新增 StaticPointExtractor（时序体素） | 简单有效，~40 行代码，零新依赖 |
| 地图文件 | 方案 A：保留 3 份 PCD | preprocess 照常生成 |
| guess_verify | config 关闭 | 任意位姿启动无先验 |
| 多假设机制 | 不加 | 接受风险，靠 TEASER++ 鲁棒性兜底 |
| ROS2 migration | 完整迁移（不保留 ROS1） | Jazzy 是 LTS |
| config 方式 | 保留 JSON 文件 | 不改 config_server，减少改动量 |
| SuperLIO 接入 | 只改 config（frame/topic 名） | shinji 架构 LIO-agnostic |
