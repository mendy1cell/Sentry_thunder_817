# PROTOCOL 404 ALIGNMENT — 0xA5/0x5A 权威从 new401 切换到 new404

> 决策记录：对齐真实下位机包 `/home/ben/VSG/reference/thunder_sentry_new530`
> 内的云台板固件 **thunder_sentry_new404**。取代
> [PROTOCOL_401_ALIGNMENT.md](PROTOCOL_401_ALIGNMENT.md)（401 版保留作历史记录）。

---

## (a) 权威来源

| 项 | 权威 |
|---|---|
| MCU 工程 | `thunder_sentry_new530/thunder_sentry_new404`（云台板，唯一 PC 链路；同包 `new430 - chassic` 为底盘板，无 usb_task/PC 链路） |
| 0xA5 RX 口径 | `application/usb_task.h` `ReceivedPacketVision_s`（**52B，12 float 含 dz2**）；`usb_task.c usb_receive_vision` 按 `sizeof=52` 校验 CRC——48B 帧整帧拒收 |
| 0x5A TX 口径 | `application/usb_task.h` `SendPacketVision_s`（28B）；bit2 由 `auto_control.c:327` 的 `rune_enable_flag` 写入 |
| 配套上位机基准 | `thunder_sentry_new530/Sentry_523 _night/rm_vision_ws/src/rm_serial_driver`（`SendPacketVision` 52B，`static_assert==52`）——与 MCU 互为配对基准 |

## (b) 变更清单（2026-10）

1. **0xA5 → 52B / 12 维 float**：`SendPacketVision` 与 `SendPacketVisionWarehouse`
   均补 `float dz2`（= 跟踪器 `state[11]`，`TargetSelector::fromFrontTrack` 已填
   `aim.another_dz`，数据源头现成）。new404 的
   `auto_control.c GimbalControlInit(..., dz, dz2, ...)` 真实消费 dz2——
   平衡/多装甲目标切换解算自本次起拿到正确的第二装甲 dz。
2. **0x5A bit2 → rune_enable（语义修正）**：new404 上该位 = rune_enable
   （`SetRuneEnable()` 现无调用者 → 线上恒 0）。删除 401 方言引入的
   `ECSData.mcu_fire_feedback` 字段（MCU 无 fire 反馈位，恒 false 属误导死面）。
   `ECSData.mode` / `ControlSignal.rune_enable` 接真值——行为零变化（bit2 恒 0），
   MCU 侧接入遥控开关后符链路端到端激活。
3. **dialect 部署配置**：`config/switches.json` 的 `dialect` 切回 `sentry`
   （new404 位域 = tracking bit0 / allow_fire bit1 / id bits2-4 / armors_num
   bits5-7；此前误配 warehouse 方言会导致 id/armors_num 错位 + allow_fire 读到
   id 低位 → `JudgeFireFlag` 永假）。

## (c) 9 包字节级核对表（vs new404）

| Header | 方向 | 字节 | 状态 |
|---:|---|---:|---|
| 0x5A | MCU→PC | 28 | ✅ 布局一致；bit2 语义已按 MCU 修正为 rune_enable |
| 0x5E | MCU→PC | 24 | ✅ 逐字段一致（`auto_control.c:244-250` 填充口径相同） |
| 0x5B/0x5C/0x5D | MCU→PC | 35/6/10 | ✅ 一致 |
| 0xA5 | PC→MCU | 52 | ✅ 本次对齐（原 48B 被 MCU 按 52B 校验整帧拒收——自瞄下发全灭的根因） |
| 0xA6 | PC→MCU | 24 | ✅ 一致（MCU 收下存 `ReceivedPacketRune`，**当前无消费者**，见 (e)） |
| 0xA4 | PC→MCU | 27 | ✅ 一致（MCU `chassis_task.c` 以 0.2× 缩放消费） |
| 0xA3 | PC→MCU | 8 | ✅ 一致（MCU 仅消费 `chassis_spin_vel` + `chassis_spin_mode` bit1；`stop_gimbal_scan` 位 MCU 不消费，与配套参考驱动行为一致） |
| CRC16 | — | — | ✅ DJI 0x8408 反射 / init 0xFFFF，查找表逐项一致 |

## (d) warehouse 车待办（52B 待对齐）

`SendPacketVisionWarehouse` 已同步扩 52B（含 dz2）。**warehouse 车 MCU
（thunde_warehouse_2025）固件把 `ReceivedPacketVision_s` 扩到 52B 之前，
该方言不得上车部署**——否则其 0xA5 因尺寸/CRC 错位全部拒收（与本次哨兵
修复前的症状相同，方向相反）。完整升级方案见
[WAREHOUSE_UPGRADE_PLAN.md](WAREHOUSE_UPGRADE_PLAN.md)。

## (e) 符链路（rune）在 new404 上的现状与激活路径

- **协议无冲突**：0xA6 与 `ReceivedPacketRune_s` 逐字节一致，收包纯存储无
  副作用。唯一约束：MCU `USB_PC_DEBUG_ENABLE` 必须保持 0（置 1 时 0xA6 头
  改作 PID 调参包 `InputPCData_s`，当前构建未开）。
- **MCU 侧三处缺口**（激活打符需电控补齐，PC 侧已就绪）：
  1. `SetRuneEnable()` 无调用者 → 0x5A bit2 恒 0，PC 永不进符模式
     （接遥控拨杆/裁判系统状态即可）；
  2. `GetReceivedPacketRunePoint()` 无消费者 → 云台不会按 0xA6 瞄准、
     射击不受 `fire_advice` 控制；
  3. **陈旧 0xA5 交互**：进符模式后 PC 停发 0xA5（仅发 0xA6），而 0xA6 同样
     续 `detect_hook(USB_TOE)` → 掉线保护不触发，`ReceivedPacketVision` 冻结在
     进符前最后一帧（若那帧 tracking=true，MCU 会追幽灵目标）。MCU 符分支应
     以 `rune_enable_flag` 为门：置位时改用 `ReceivedPacketRune` 瞄准并忽略
     陈旧的 `ReceivedPacketVision`——消费逻辑与该坑一并填掉。

## (f) ON-ROBOT CHECKLIST（无法自动化）

1. **USB_TOE 恢复在线**：MCU `detect_task` 面板 USB_TOE 持续在线（0xA5 按
   52B 通过 CRC，`detect_hook` 勾住）——这是本次修复的直接验证信号；
2. **开火链路**：`allow_fire=1` 且误差进窗时 `JudgeFireFlag` 触发开火
   （bitfield 位域正确性）；
3. 401 版清单第 1/3 项（detect_color 方向台架验证、端到端跟踪回环）仍然有效。
