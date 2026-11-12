# BRIDGE_SPEC —— 框架 ⇄ ROS 决策层 UDP 桥接线协议（T12 定稿）

> 单一事实来源（框架侧实现）：`src/app_plugin/include/bridge_protocol.hpp`
> ROS 侧手工镜像（T13，两侧构建体系隔离、不共享包含路径）：
> `ros_bridge/rm_frame_bridge/include/rm_frame_bridge/bridge_protocol.hpp`
> **两侧文件头部注释互指；任何字节布局变更必须双侧同步改并升 version。**

## 1. 目的与拓扑

rm-vision 链路整体迁入本框架后，框架本体零 ROS 依赖（Must NOT）。导航/决策层
（ROS 2）与框架之间通过**两个独立进程 + 单播 UDP 双向桥**互通，两侧可单独重启：

```
ROS 决策层 (rm_frame_bridge, T13)                 框架 (DecisionBridge 插件, T12)
  /cmd_vel_chassis /robot_control /cmd_spin  ──┐   ┌──  kEcs / kReferee (LatestChannel)
                                               │   │
        ChassisCommand 帧 (type 1)  ═══════════╪══▶│  UDP recv → push kChassisCmd buffer
        RefereeData 帧    (type 2)  ◀══════════╪═══│  UDP send（限频 ≤50Hz）
        SelectedTarget 帧 (type 3)  ◀══════════╧═══│  UDP send（限频 ≤50Hz）
                                                  └── kChassisCmd (LatestBuffer) → SendEncoder → 串口 0xA4/0xA3
```

- 框架侧 `DecisionBridge`：独立线程组，declare =
  `input_channel<RefereeData>(kReferee)` + `input_channel<ECSData>(kEcs)` +
  `output_buffer<ChassisCommand>(kChassisCmd)`（Buffer 单生产者=本插件、
  单消费者=SendEncoder，拓扑成立，见 plugin_topics.hpp 台账）。
- 传输：UDP/IPv4 单播，**一个数据报 = 恰好一帧**（无流式/无分包/无重传）。

## 2. 输出集审计（G12，编码前冻结）

对参考工作区 `rm_vision_ws/src`（本仓库外）grep 本桥输出话题的订阅点：

```
grep -rn "subscribe" /home/ben/VSG/reference/rm_vision_ws/src --include=*.cpp --include=*.py \
  | grep -i "tracker/target|all_robot_hp|game_status|robot_status"
→ 0 条（决策订阅代码不在该工作区）
```

发布侧事实（`rm_serial_driver/src/rm_serial_driver.cpp:151-162`）：
`/all_robot_hp`(QoS depth 3)、`/robot_status`(depth 10)、`/game_status`(depth 1)、
`/tracker/target`(SensorDataQoS)。决策代码不在本仓库 → **按话题存在性保守全保留**，
输出集冻结为上述 4 话题；ROS 侧（T13）负责把 type 2/type 3 帧映射回这 4 个话题。

## 3. 帧格式（定长二进制，禁明文 JSON）

```
┌─────────┬─────────┬──────┬─────────┬────────┐
│ magic   │ version │ type │ payload │ CRC16  │
│ 4 B     │ 1 B     │ 1 B  │ 定长     │ 2 B LE │
└─────────┴─────────┴──────┴─────────┴────────┘
```

| 域 | 值 / 说明 |
|---|---|
| magic | ASCII `"RMBR"` = `0x52 0x4D 0x42 0x52`（4 B，帧首同步） |
| version | `1`（1 B）。不识别的 version → 整帧丢弃（前向兼容保留域） |
| type | 类型表见 §4（1 B） |
| payload | 按 type 定长，见 §4；**小端**（目标平台 x86_64/aarch64 均 LE） |
| CRC16 | 反射多项式 **0x8408**、init **0xFFFF**，校验范围 = magic+version+type+payload（CRC 自身除外），低字节在前追加 —— **与冻结串口协议同一算法**（复用 `crc16::Append_CRC16_Check_Sum` / `Verify_CRC16_Check_Sum`，`src/app_plugin/common/protocol/crc.{hpp,cpp}`） |

接收端校验顺序（先短路径后重计算）：长度下界(≥8B) → magic → version → type →
精确长度（各 type 帧总长唯一，见 §4） → CRC。任一失败 → **整帧丢弃并计数**
（丢弃不回应、不重同步——UDP 数据报边界即帧边界，垃圾只可能是恶意/错配流量）。
超长数据报（接收缓冲 2048 B 装不下 → recvfrom 截断）同样判 BadLength 丢弃。

## 4. 类型表

### type 1 —— ChassisCommand（ROS → 框架，37 B）

payload 29 B，字段序对齐 `ChassisCommand.hpp` 定义序：

| 偏移 | 类型 | 字段 | 语义（对齐 T13 订阅源） |
|---|---|---|---|
| 0 | f64 | linear_x | `/cmd_vel_chassis` twist.linear.x |
| 8 | f64 | linear_y | twist.linear.y |
| 16 | f64 | angular_z | twist.angular.z |
| 24 | u8 | stop_gimbal_scan | `/robot_control` 布尔位（0/1） |
| 25 | f32 | chassis_spin_vel | `/cmd_spin` data |

帧总长 = 6 + 29 + 2 = **37 B**。框架侧收到合法帧 → 覆写式 push 到
`kChassisCmd` LatestBuffer（单槽，latest-wins），由 SendEncoder 编码为
0xA4(27B)+0xA3(8B) 走串口发出。

### type 2 —— RefereeData（框架 → ROS，50 B）

payload 42 B，**字段序逐字段对齐 `RefereeData.hpp` 定义序**（0x5B/0x5C/0x5D 的
合并累积快照）：

| 偏移 | 类型 | 字段 |
|---|---|---|
| 0..31 | u16 × 16 | red_1..red_5, red_7, red_outpost, red_base, blue_1..blue_5, blue_7, blue_outpost, blue_base（声明序） |
| 32 | u8 | game_progress |
| 33 | u16 | stage_remain_time |
| 35 | u8 | robot_id |
| 36 | u16 | current_hp |
| 38 | u16 | shooter_heat |
| 40 | u8 | team_color（0=红 1=蓝） |
| 41 | u8 | is_attacked |

帧总长 = 6 + 42 + 2 = **50 B**。ROS 侧映射回 `/all_robot_hp` + `/game_status` +
`/robot_status`。

### type 3 —— SelectedTarget（框架 → ROS，87 B）

payload 79 B = **ECSData 摘要 + 选择结果摘要**（对齐原 `/tracker/target` 的决策
可观测性，rm_serial_driver.cpp:160-162）：

| 偏移 | 类型 | 字段 | 语义 |
|---|---|---|---|
| 0 | u8 | enemy_color | ECSData 摘要：0=Red 1=Blue（待检测敌方色；0x5D 到达后为裁判优先反色）。原 my_color，2026-09 重命名，线字节布局不变。 |
| 1 | u8 | is_start | ECSData 摘要（本迁移恒 1，见 0x5A 映射表） |
| 2 | u8 | is_ready | ECSData 摘要（本迁移恒 1） |
| 3 | f64 | yaw | ECSData 摘要：云台姿态 |
| 11 | f64 | pitch | |
| 19 | f64 | roll | |
| 27 | u8 | mode | AimMode 枚举值（AutoAim=1..BaseBottom=7，ECSData.mode 同源） |
| 28 | u8 | tracking | TrackResult.tracking |
| 29 | u8 | id | 目标 id，`kTargetIdMap` uint8 编码（""/outpost→0，"1".."5"→1..5，guard→6，base→7） |
| 30 | u8 | armors_num | TrackResult.armors_num |
| 31..78 | f32 × 12 | state[12] | 12 维 EKF 状态（x,y,z,yaw,vx,vy,vz,v_yaw,r1,r2,dz,dz2 —— 与 0xA5 TargetState.state 同序） |

帧总长 = 6 + 79 + 2 = **87 B**。

> **T12 框架侧填充现状（诚实披露）**：`track` LatestBuffer 的单消费者槽位在
> 拓扑上已由 PlannerControl 占用（见台账），DecisionBridge 无法再订阅它，因此
> T12 发出的 type 3 帧中 **ECSData 摘要段为实值、选择结果段
> （tracking/id/armors_num/state[12]）恒为零值**。字节布局在本规格中一次性冻结，
> 供后续把选择结果经新 channel 暴露后无损接入；ROS 侧按"零值 = 本帧无选择结果"
> 处理。mode 字段取 ECSData.mode（与 TrackResult.mode 同源同值）。

## 5. 速率与丢包容忍语义

| 方向 | 速率约定 | 丢包容忍 |
|---|---|---|
| 指令（type 1，ROS→框架） | **latest-wins**：框架侧 kChassisCmd 为单槽覆写 buffer，语义与 LatestChannel 一致；上游发送频率不限（SendEncoder 每轮 try_pop 至多消费 1 条） | UDP 丢一帧只意味着"少一次中间指令"，最新指令到达即收敛；无需序号/重传 |
| 裁判/选靶（type 2/3，框架→ROS） | **≤50 Hz 每流独立限频**（默认 20 ms 最小发送间隔，可配）：channel 有新值才发，新值到达频率超限时按 latest-wins 跳帧 | 状态量语义：每帧自包含全量快照，丢帧由下一帧覆盖；ROS 侧无需检测丢包 |

## 6. 错误语义（框架侧实现契约）

- 单次 `process()` 阻塞 ≤50 ms：`SO_RCVTIMEO = 50 ms` 只施加于本轮**第一个**
  recvfrom；后续排空用 `MSG_DONTWAIT`，且每轮至多处理 64 个数据报。
- ROS 侧离线（ICMP port unreachable → `send` 返回 `ECONNREFUSED`）：**计数 +
  1 Hz 限频 WARN，绝不崩溃、不重连阻塞**；TX 用 connect() 过的 UDP socket，
  下一轮照常重试（UDP 无连接状态，恢复即通）。
- 坏包（magic/version/type/长度/CRC 任一失败）：丢弃 + 分类计数，1 Hz 汇总日志。
- 任何异常不得逃出 `process()`（G8 #3）。

## 7. 配置

框架侧 `config/plugins/DecisionBridge.json`（declare() 内解析校验，fail-fast）：

| 字段 | 类型 | 校验 | 默认 |
|---|---|---|---|
| listen_port | int | 1..65535（框架侧 UDP 绑定端口） | — |
| ros_side_host | string | 非空（ROS 桥主机名/IP） | — |
| ros_side_port | int | 1..65535（ROS 桥 UDP 端口） | — |
| min_tx_interval_ms | int | 0..1000（出向限频，0=不限） | 20 |

ROS 侧参数（T13）：`frame_host` / `frame_port`（= 本侧 listen_port）/
`ros_listen_port`（= 本侧 ros_side_port）——两文件成对镜像。

> **互联契约（T13 必须遵守）**：框架侧 socket 对 ros_side_host:ros_side_port
> `connect()`，内核因此**只接受源地址 = 该端点的数据报**（错配/第三方流量
> 天然被过滤）。这要求 ROS 桥用**绑定在 ros_listen_port 的单一 socket**
> 双向收发（向 frame_host:frame_port 发 type 1、在同 socket 收 type 2/3），
> 不得用临时源端口发送。

## 8. 测试与证据

- `tests/bridge_loopback_test.cpp`（ctest -R bridge）：三种帧编解码回环全等
  （含 CRC 校验与 37/50/87B 尺寸断言）、坏 magic/version/type/长度/坏 CRC 的
  classify 分类 + UDP 路径丢弃分类计数、socket 回环（测试进程向 listen_port
  发帧 → BridgeCore::recv_round——即插件 process() 的同一条 RX 路径与 push
  回调——断言解码输出；注入 RefereeData/SelectedTarget → ROS 侧端口收到
  二进制帧+CRC 通过+解码全等）、出向限频、空闲阻塞 ≤SO_RCVTIMEO 上界、
  ROS 侧离线 ECONNREFUSED 计数不崩+对端恢复直通、配置解析校验（fail-fast）。
  测试遵循 receive_decoder_test 先例：纯逻辑头相对路径引入（DecisionBridgePlugin
  只额外包 glog 限频与 Context 端点缓存，组网正确性由 Context check_io_network
  在装配期校验，T9 冒烟覆盖），tests 构建脚本不动。
- 证据：`.omo/evidence/task-12-rm-vision-to-autoaim-frame.txt`
