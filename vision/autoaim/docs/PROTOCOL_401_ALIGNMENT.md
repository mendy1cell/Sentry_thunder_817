# PROTOCOL 401 ALIGNMENT — 0xA5 权威从 526 冻结契约切换到真实 MCU 方言

> **【已废弃 2026-10】本文档已被 [PROTOCOL_404_ALIGNMENT.md](PROTOCOL_404_ALIGNMENT.md)
> 取代**：实际配对 MCU 为 thunder_sentry_new404（0xA5 52B/12 float 含 dz2，
> 0x5A bit2 = rune_enable）。本文保留作历史决策记录，其中 "48B/11 维 /
> fire 反馈 / mcu_fire_feedback" 的现行结论一律以 404 版为准。
> (c) 章上车核对清单第 1/3 项仍有效。

> 决策记录：自瞄链与真实配对 MCU 的串口协议权威口径更替。本文件是
> `docs/MIGRATION_NOTES.md`（rm_vision 迁移偏差）之外的一份独立协议对齐记录，
> 记录 2026-08 的 0xA5 pivot 及随之而来的 rune 关闭语义与上车核对清单。

---

## (a) 决策记录

### 权威更替

| 项 | 更替前（526 冻结契约） | 更替后（MCU 401 方言，权威） |
|---|---|---|
| 权威来源 | `rm_vision_ws` 的 526 系列 `packet.hpp`（52B） | `thunder_sentry_new401/application/usb_task.h` 的 `ReceivedPacketVision_s`（48B） |
| 0xA5 TX 目标帧 | 52B，12 维（含 `dz2`） | **48B，11 维**（`dz2` 不上线） |
| 0x5A RX bit2 | `rune_enable`（大符使能） | **`fire` 反馈**（MCU fire 状态） |
| rune 路径 | 由 0x5A `rune_enable` 位驱动 | 真实硬件**关闭**；保留模拟激活 |

### 理由

- **真实配对 MCU 说 48B / 11 维 float**：`usb_task.h` 的
  `ReceivedPacketVision_s` 只有 `x,y,z,yaw,vx,vy,vz,v_yaw,r1,r2,dz` 11 个 float
  （`dz2` 不存在于线上）。
- **52B 契约来自另一条 MCU 血统**（526 系列），与本机器人实际搭载的
  thunder_sentry_new401 MCU 不符。52B 帧会被真实 MCU 按 48B 口径截断/错位解析。
- CRC16（反射 0x8408 / init 0xFFFF）、0x5E（24B）、0xA4 Twist（6 float）、0xA3
  等其余包**已对齐**，本次不动。

### 改了什么

1. `SendPacketVision`（0xA5）：`static_assert` 52 → 48，删除 `float dz2`；
   编码器只发 `state[0..10]`（`dz` 在内），`dz2`（`state[11]`）仍保留在跟踪器
   内部 12 维状态，只是不再上线。
2. `ReceivePacketVision`（0x5A）：bit2 语义从 `rune_enable` 改为 `fire`
   （fire 反馈）。
3. `mapping.hpp`：`to_ecs_data` 恒以 `to_aim_mode(false)` 产 `mode=AutoAim`
   （真实线无 rune_enable 位）；`mcu_fire_feedback` 由 bit2 填充；
   `to_control_signal` 的 `rune_enable` 恒 false。`to_aim_mode` 本体不变。
4. `ECSData` 新增 `mcu_fire_feedback`（纯增量字段，台架观测 MCU fire 状态）。

---

## (b) rune 预留状态

- **全部 rune 代码原样保留**：`tracker/fire_control` 的 rune 分支、
  `rune_ballistics`、`power_rune_cmd`、0xA6 编码（`SendPacketRune` 24B）均未改。
- **模拟激活路径（保留）**：`debug_sim_no_serial` profile 装配
  `MockReceiveDecoder`（`MockReceiveDecoder.json` 的 `rune_enable:true`），
  直接经 `to_aim_mode` 合成 `mode=SmallRune`，使 rune 分支在无硬件全链联调中
  可达。`tests/rune_loopback_test.cpp`（0xA6）保持绿色，是 rune 路径保留的
  可执行证明。
- **真实硬件关闭机制**：真实 0x5A 的 bit2 是 `fire` 而非 `rune_enable`，
  `to_ecs_data` 恒 `mode=AutoAim` → `rune::isRuneMode()` 恒 false → rune 代码
  路径在真实硬件零执行。
- **未来重新启用**：需要 MCU 侧执行 0xA6 大符指令（当前 MCU 无 0xA6 执行路径，
  见本仓库分析），并恢复 0x5A 侧 rune 使能位的语义——两者都在 MCU 固件侧，
  PC 侧代码无需回滚。

---

## (c) ON-ROBOT CHECKLIST（无法自动化）

> 以下三项必须在真实硬件（MCU + 双相机 + 串口）上人工核对，本仓库测试无法覆盖。

1. **detect_color 语义方向**：MCU `SendPacketVision_s.detect_color` 打包的是
   `get_team_color()`（**很可能是己方色**），而 PC 契约的 `my_color` 是**敌方色**
   语义。台架测试：预设 `PRESET_SELF_COLOR=红`，则**红色装甲必须不被跟踪**、
   **蓝色装甲必须被跟踪**；若方向相反，MCU 侧一行修复（发送前取反或改打包源）。
2. **0x5E GimbalState 字节布局逐字段确认**：MCU `SendPacketGimbalState_s`（24B）
   与 PC `ReceivePacketGimbalState`（24B）逐字段核对（`small_yaw_ready` 位域 +
   5 float + CRC），确认无字段序/位域偏差。
3. **真实回环**：`debug_no_serial` + 真实硬件的组合下，MCU 必须日志打印合法的
   0xA5 接收（CRC 通过），PC 必须端到端跟踪到装甲（`[ReceiveDecoder] rx stats`
   + `[PlannerControl] selection: source=front` 出现）。
