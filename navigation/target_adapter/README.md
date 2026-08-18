# target_adapter

`/tracker/target`(auto_aim_interfaces/Target, 视觉 odom 系) 到
`/tracker/autoaim`(interfaces/TrackerOutput, base_link 系) 的 fail-closed
帧适配节点(整合计划 task 6)。

## 话题与帧契约

| 方向 | 话题 | 类型 | 帧 |
|---|---|---|---|
| 订阅 | `/tracker/target` | `auto_aim_interfaces/msg/Target` | `header.frame_id`(视觉 odom,不与 LIO odom 等同) |
| 发布 | `/tracker/autoaim` | `interfaces/msg/TrackerOutput` | `child_frame`(默认 `base_link`) |

## 转换语义

- TF2 查找 `child_frame <- header.frame_id`,先按消息时间戳(超时
  `timeout_sec`),失败再退回最新变换;两者都失败则**完全抑制输出**并
  节流告警 —— 绝不发布陈旧目标。
- 输出 `header.stamp` = 输入消息时间戳;`header.frame_id` = `child_frame`。
- `GlobalTarget.id` 与 `tracker_id` 均取自 `Target.id`(tracker 的
  tracked_id,即装甲板编号字符串,如 `"3"`、`"outpost"`)—— 这是
  nav_cv_bridge 融合与 MaskID 判定实际消费的标识。
- 视觉 odom 与 LIO odom 语义不可互换:本节点从不假设两帧同名即同源,
  一律走 TF 查找;源帧必须是统一 TF 树中真实可解析的帧(由统一
  bringup 的 vision 帧接线负责,task 9)。

## 抑制(fail-closed)规则

1. `tracking == false`:tracker 自身未确认目标;
2. `header.frame_id` 为空:源帧不可知;
3. 位置含 NaN/Inf;
4. 消息时间戳距今超过 `stale_age_sec`(默认 1.0 s;未来时间戳容忍);
5. 所需 TF 在超时内不可用(含回退最新之后)。

## 参数

| 参数 | 类型 | 默认 | 说明 |
|---|---|---|---|
| `child_frame` | string | `base_link` | 输出目标帧 |
| `timeout_sec` | double | `0.05` | 单次 TF 查找超时 |
| `stale_age_sec` | double | `1.0` | 输入时间戳最大年龄 |

## 测试

- `test_target_conversion`:变换数学(恒等/平移/旋转)与校验规则的
  精确断言。
- `test_target_adapter_node`:合成 TF + 合成 Target 的节点级行为(坐标
  精确比对、无 TF/陈旧/未跟踪/畸形输入的零输出抑制、最新变换回退)。
  全部离线,不依赖 bag 或硬件。

## 启动

由 `hero2025_nav_bringup/launch/vision_targets.launch.py` 组合(经
`modes_launch.py vision_targets:=true` 显式开启,默认关闭)。
