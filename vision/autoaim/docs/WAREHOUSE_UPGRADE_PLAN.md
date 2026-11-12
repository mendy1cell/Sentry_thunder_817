# WAREHOUSE 升级计划 — thunde_warehouse_2025 云台板对齐 AutoAim_Thunder_826（52B 协议）

> 读者：电控组（写 C，用 Keil）。本计划基于 warehouse 云台板**真实源码**
> （`/home/ben/VSG/reference/thunde_warehouse_2025/gimbal/`）与 PC 侧冻结协议
> （`src/app_plugin/common/protocol/packet.hpp`，2026-10 起权威 = thunder_sentry_new404，
> 见 [PROTOCOL_404_ALIGNMENT.md](PROTOCOL_404_ALIGNMENT.md)）逐字节核对写成。
> 取代 [MCU_TODO_thunde_warehouse.md](MCU_TODO_thunde_warehouse.md) 中 "0xA5 48B 接收零改动"
> 的结论（该结论在 PC 升 52B 后失效）。

---

## 0. 背景与升级目标

PC 侧自瞄已于 2026-10 将 0xA5 目标帧从 **48B/11 float 扩到 52B/12 float（新增 `dz2`）**
（对齐哨兵 new404 MCU）。**warehouse 云台板固件若不跟进，PC 发出的每一帧 0xA5
都会因 CRC 校验长度错位被丢弃——自瞄整链失效**（与哨兵修复前的症状完全相同）。

升级后 warehouse 车与 PC 的配套关系：

| PC 侧 | 值 |
|---|---|
| 运行 profile | `thunder_warehouse`（`scripts/use_profile.sh thunder_warehouse`） |
| 协议方言 | `config/switches.json` → `"dialect": "warehouse"` |
| 链路 | 前相机 + 真实串口，无后相机、无 DecisionBridge |

## 1. 现状盘点（已核对两套源码）

| 项 | warehouse 现状 | 结论 |
|---|---|---|
| 0xA5 RX | `Usart_task.h ReceivedPacketVision_s`：48B / 11 float，byte1 = tracking(bit0) \| id(bits1-3) \| armors_num(bits4-6) \| reserved(bit7) | 位域**已匹配** PC warehouse 方言；**缺 dz2，长度差 4 字节 → 必改（P0-1）** |
| 0xA5 消费 | `Devices/Vision/auto_control.c:147-151` `GimbalControlInit(..., r1, r2, dz, armors_num, ...)`，注释"这个变量是 z2 但现在还不知道要用什么变量" | **dz2 一加，这个 TODO 直接解决**（P0-1 顺带） |
| 0x5A TX | `SendPacketVision_s` 28B；bit2 字段名 `fire`，**全工程无人写该位**（恒 0） | PC 现把 bit2 解码为 rune_enable；恒 0 = 安全，但需防回归（P0-2） |
| referee 转发 | 0x5B/0x5C/0x5D 宏与 duration 字段已定义，**发送函数不存在** | 需补（P1-1） |
| USB 在线检测 | `detect_hook(USB_TOE)` 被注释 | 建议恢复（P1-2） |
| 0xA6 RX | `ReceivedPacketGimbalCmd_s`（云台指令，**与 PC 的 0xA6 大符包语义不同**）；`data_valid` 排在 checksum 之后 → CRC 校验窗口错位 bug；消费端是死 TODO | 暂无冲突（PC 只在符模式发 0xA6，本车不打符）；裁定 + 顺手修（P2-1） |
| 0xA7 RX | `ReceivedPacketShootCmd_s` 射击指令，消费端死 TODO | 保留不动 |
| 0x5E | 无此帧 | 不需要（本车无后相机），跳过 |
| CRC16 | DJI 实现（反射 0x8408 / init 0xFFFF） | ✅ 一致，不动 |

## 2. P0 — 不做就不能上车（预计 0.5 天）

### P0-1：`ReceivedPacketVision_s` 扩 52B（加 dz2）

`gimbal/Task/Usart_task.h`，唯一改动点——在 `float dz;` 后加一行：

```c
typedef struct
{
    uint8_t header;
    bool tracking : 1;
    uint8_t id : 3;         // 0-outpost 6-guard 7-base
    uint8_t armors_num : 3; // 2-balance 3-outpost 4-normal
    uint8_t reserved : 1;
    float x;
    float y;
    float z;
    float yaw;
    float vx;
    float vy;
    float vz;
    float v_yaw;
    float r1;
    float r2;
    float dz;
    float dz2;              // ← 新增：第二装甲 dz（52B 契约，2026-10）
    uint16_t checksum;
} __attribute__((packed)) ReceivedPacketVision_s;
```

- 解析代码**零改动**：`usb_receive_vision()` 用 `sizeof(ReceivedPacketVision_s)` 做
  CRC，自动跟随到 52。
- byte1 位域**保持不动**（warehouse 方言已与 PC 匹配）。
- 消费端顺手修：`auto_control.c:150/179` 两处 `ReceivedData->dz, // 这个变量是
  z2...` 注释处，把 `GimbalControlInit` 的 z2 参数改传 `ReceivedData->dz2`
  （如果该函数的 z2 形参语义就是第二装甲 dz；不确定就先只存不消费，不影响 CRC）。

### P0-2：0x5A bit2 语义钉死（rune_enable，恒 0）

PC 侧现在把 0x5A bit2 解码为 `rune_enable`（符模式开关，见 PROTOCOL_404_ALIGNMENT.md）。
warehouse 结构体里该位叫 `fire` 且无人写——**行为安全，但名字在撒谎**。改法：

```c
    bool rune_enable : 1;   // 0-off 1-on（PC 侧解码为符模式开关；本车不用，恒 0）
```

并保证任何代码**永远不置位**该 bit——一旦置 1，PC 会切进大符模式（0xA6 链路），
而本车 MCU 的 0xA6 是云台指令包，语义完全不同。

## 3. P1 — 上场前应做（预计 1 天）

### P1-1：referee 转发 0x5B / 0x5C / 0x5D

PC 侧裁判链路（敌色合并、DecisionBridge 上报导航）依赖这三帧。**直接从
thunder_sentry_new404 的 `usb_task.c` 抄三个函数**（`usb_send_AllRobotHP` /
`usb_send_GameStatus` / `usb_send_RobotStatus`，约 80 行）：字段序、尺寸
（35/6/10B）、发送节奏（t=100 → ~10Hz）与本车 `usb_send_duration` 已有字段
一一对应，数据源接本车 referee 解析（`game_robot_HP` / `game_status` /
`robot_status` + `get_shoot_heat()` + `get_is_attack()`）。

### P1-2：恢复 USB 在线检测

`usb_receive()` 里 `detect_hook(USB_TOE)` 被注释——PC 掉线时云台无保护。
恢复 detect_task 的 USB_TOE 注册 + 掉线时云台保持/回中（参照 new404
`auto_control.c:315` 的 `toe_is_error(USB_TOE)` 分支）。

## 4. P2 — 裁定与择机（不阻塞上车）

### P2-1：0xA6 双语义冲突裁定 + CRC 窗口 bug

- warehouse 的 0xA6 = 云台指令包（`ReceivedPacketGimbalCmd_s`）；PC 的 0xA6 =
  大符包（`SendPacketRune`）。**当前无冲突**：PC 仅在符模式发 0xA6，本车不打符。
  但只要将来想给 warehouse 车接 PC 大符或 PC 直控云台，必须先把其中一路改
  header（建议云台指令改 0xA9）。
- 顺手修 0xA6 的 CRC 窗口 bug：`data_valid` 排在 `checksum` 之后，导致
  `verify_CRC16_check_sum(buf, sizeof)` 的校验窗口错位。把 `data_valid` 挪到
  `checksum` 之前（本地接收方，PC 不发这包，无兼容性包袱）。

## 5. 验收清单（台架，无法自动化）

1. PC 发 52B 0xA5 → MCU `usb_receive_vision` CRC 通过（可在 `ReceivedPacketVision`
   打断点观察 dz2 值随目标变化）；
2. 0x5A bit2 恒 0（PC 日志无 "Rune mode ENABLED"）；
3. 0x5B/0x5C/0x5D 到达 PC（`[ReceiveDecoder] rx stats: 0x5B/0x5C/0x5D` 计数增长）；
4. 拔 USB → 云台进入掉线保护（P1-2 生效）；重插 → PC 1Hz 重连恢复；
5. 端到端：跟踪装甲 → `[PlannerControl] selection: source=front` → MCU 开火
   （发火决策在 MCU 侧，PC 的 allow_fire 位在 warehouse 方言下不下发）。

## 6. PC 侧配套（部署时执行，勿提前）

```bash
scripts/use_profile.sh thunder_warehouse
# config/switches.json: "dialect": "warehouse"
# 注意：MCU 完成 P0-1 之前，保持 dialect=sentry + plugins profile（哨兵车），
# 切勿让 52B 帧打到未升级的 warehouse MCU 上。
```

## 7. 工作量汇总

| 项 | 量级 | 阻塞上车 |
|---|---|---|
| P0-1 0xA5 +dz2 | 一行 struct + 两处消费点 | **是** |
| P0-2 bit2 改名钉死 | 一行 + 注释 | **是**（防回归） |
| P1-1 referee 转发 | ~80 行（从 new404 抄） | 否（强烈建议） |
| P1-2 USB 在线检测 | ~20 行 | 否（强烈建议） |
| P2-1 0xA6 裁定+修 bug | 裁定文档级 + 字段挪位 | 否 |
