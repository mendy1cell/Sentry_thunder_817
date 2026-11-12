# MCU TODO — thunde_warehouse_2025 云台板补齐清单（PC ↔ MCU 串口协议对齐）

> **【部分失效 2026-10】PC 侧 0xA5 已扩 52B/12 float（含 dz2，对齐 new404）**：
> 本文 §0.1 "两种方言都是 48B / 11 个 float" 与 "0xA5 接收零改动" 的结论失效，
> warehouse MCU 必须扩 `ReceivedPacketVision_s` 到 52B 后才能对接 PC。
> 现行升级方案以 [WAREHOUSE_UPGRADE_PLAN.md](WAREHOUSE_UPGRADE_PLAN.md) 为准；
> 本文 referee 转发 / 0xA6 CRC bug / 0x5E 三项分析仍然有效（已并入新计划 P1/P2）。

> 读者：电控组（写 C，用 Keil）。本清单是 thunde_warehouse_2025 云台板固件
> 与 PC 侧自瞄对齐所需的**最小改动**。读完可直接动手，不需要再翻 PC 代码库。
>
> 权威文件（PC 侧，冻结串口协议的唯一事实来源）：
> `src/app_plugin/common/protocol/packet.hpp`
> 本文所有帧的字节布局、字段顺序、位域、尺寸、校验和语义都从该文件逐字节抄录，
> 已与云台板现有代码逐一核对，不虚构任何字段。

---

## 0. 背景与结论

**链路**：云台板（thunde_warehouse_2025，STM32H723）经 USB CDC HS 虚拟串口
连 PC 侧自瞄（AutoAim_Thunder_826，即 `/dev/ttyACM0`）。链路无流控，靠
`帧头 + 已知长度 + CRC16` 拆包。

**对齐检查结论（已核对两套代码）**：

| 项 | 状态 |
|---|---|
| 0x5A 云台姿态帧（28B） | ✅ 已对齐，云台板已在发（`usb_send_vision`） |
| CRC16 算法 | ✅ 一致，都是 DJI 实现（见 §1） |
| 传输层（CDC + 帧头扫描 + CRC 过滤） | ✅ 已对齐 |
| 0xA5 目标帧（48B，11 维 float） | ⚠️ PC 侧将切 warehouse 方言（见 §0.1），MCU 现有 `ReceivedPacketVision_s` 位域已匹配，**接收零改动** |
| 0x5B / 0x5C / 0x5D referee 转发 | ❌ MCU 侧未实现（宏已定义，无发送代码）—— 需求 1 |

**本清单共 3 项**：

| # | 需求 | 优先级 | 本车是否必需 |
|---|---|---|---|
| 1 | referee 转发 0x5B / 0x5C / 0x5D | 必做 | 是 |
| 2 | 0xA6 校验 CRC 窗口 bug | 建议修 | 否（不用大符，但留着迟早踩） |
| 3 | 0x5E gimbal_state 帧 | 可选 | 否（本车无后相机） |

### 0.1 0xA5 方言切换说明（MCU 侧不用改，只需知道）

PC 侧 0xA5 帧历史上是「401 方言」位域，现切到「warehouse 方言」，切换由
`config/switches.json` 的 `dialect` 键控制。PC 侧 `src/core/utility/switch_config/`
组件负责读它，`dialect` 只接受精确的 `"sentry"`（即旧的 401 冻结方言，别名
thunder_sentry_new401）或 `"warehouse"` 两个值，缺失/未知值会启动即中止。
当前 `config/switches.json` 已落盘且已置 `"dialect": "warehouse"`；
`config/runtime_config.json` 的 `_note_thunder_warehouse` 也已写明
`thunder_warehouse` profile 与 `dialect=warehouse` 的配对关系。

两种方言都是 48B / 11 个 float，只有 `byte[1]` 位域不同：

| bit | sentry / 401 方言（旧） | warehouse 方言（新，目标） |
|---|---|---|
| bit0 | tracking | tracking |
| bit1 | allow_fire | id[0] |
| bit2 | id[0] | id[1] |
| bit3 | id[1] | id[2] |
| bit4 | id[2] | armors_num[0] |
| bit5 | armors_num[0] | armors_num[1] |
| bit6 | armors_num[1] | armors_num[2] |
| bit7 | armors_num[2] | reserved（恒 0） |

要点：

- warehouse 方言**没有 `allow_fire` 位**。PC 不发火控决策，发火逻辑在 MCU 侧。
- MCU 现有 `gimbal/Task/Usart_task.h` 的 `ReceivedPacketVision_s` 位域就是
  `tracking:1 / id:3 / armors_num:3 / reserved:1`，与 warehouse 方言一致。
  **0xA5 接收路径不需要任何改动。**
- 时序提醒：只要 PC 侧部署还在按 `sentry`（401）方言编码，MCU 按 warehouse
  位域解析就会读到错位的 `id` / `armors_num`，属预期现象，不是固件 bug。
  联调以「PC 侧已切 warehouse（`switches.json` 置 `"warehouse"` 并重新部署）」为前提。

---

## 1. 通用约定（写代码前先记住这三条）

1. **字节序**：全部小端（little-endian）。STM32 本身就是小端，`uint16_t` /
   `float` 直接放结构体、`memcpy` 发出去即可，不要手动颠倒字节。
2. **CRC16**：用你板上现成的 DJI 实现 `gimbal/Controller/CRC8_CRC16.c`。
   反射多项式 `0x8408`、初值 `0xFFFF`、结果**低字节在前**、覆盖范围是
   「帧头 + 载荷」（即除 checksum 本身外的整帧前 `N-2` 字节）。两个现成函数：
   - 发送端：`append_CRC16_check_sum((uint8_t *)&pkt, sizeof(pkt));`
   - 接收端：`verify_CRC16_check_sum((uint8_t *)buf, len);`
3. **帧格式**：`[header(1B)][payload(N-3B)][crc_lo][crc_hi]`，无长度域、无转义。
   收/发两端都靠「帧头字节 → 查表定长 → CRC 校验」拆包。

`Usart_task.c` 已经 `#include "CRC8_CRC16.h"`（第 8 行），直接调用即可。

---

## 2. 需求 1【必做】referee 转发 0x5B / 0x5C / 0x5D

云台板把裁判系统数据打包成下面三帧，经 USB CDC 发给 PC。三个帧头宏你已有
（`gimbal/Task/Usart_task.c` 第 19-21 行），只差 struct 定义和发送代码。

### 2.1 帧布局（逐字节）

**0x5B 全场机器人血量（35B）**

| offset | 长度 | 字段 | 类型 | 说明 |
|---:|---:|---|---|---|
| 0 | 1 | header | u8 | 恒 `0x5B` |
| 1 | 2 | red_1_robot_hp | u16 LE | 红方英雄 |
| 3 | 2 | red_2_robot_hp | u16 LE | 红方工程 |
| 5 | 2 | red_3_robot_hp | u16 LE | 红方 3 号步兵 |
| 7 | 2 | red_4_robot_hp | u16 LE | 红方 4 号步兵 |
| 9 | 2 | red_5_robot_hp | u16 LE | 红方 5 号步兵 |
| 11 | 2 | red_7_robot_hp | u16 LE | 红方哨兵 |
| 13 | 2 | red_outpost_hp | u16 LE | 红方前哨站 |
| 15 | 2 | red_base_hp | u16 LE | 红方基地 |
| 17 | 2 | blue_1_robot_hp | u16 LE | 蓝方英雄 |
| 19 | 2 | blue_2_robot_hp | u16 LE | 蓝方工程 |
| 21 | 2 | blue_3_robot_hp | u16 LE | 蓝方 3 号步兵 |
| 23 | 2 | blue_4_robot_hp | u16 LE | 蓝方 4 号步兵 |
| 25 | 2 | blue_5_robot_hp | u16 LE | 蓝方 5 号步兵 |
| 27 | 2 | blue_7_robot_hp | u16 LE | 蓝方哨兵 |
| 29 | 2 | blue_outpost_hp | u16 LE | 蓝方前哨站 |
| 31 | 2 | blue_base_hp | u16 LE | 蓝方基地 |
| 33 | 2 | checksum | u16 LE | CRC16，低字节在前 |

⚠️ **没有 6 号位**（6 号是空中机器人/雷达站，不占血量位）。红 5 之后直接是红 7。

**0x5C 比赛状态（6B）**

| offset | 长度 | 字段 | 类型 | 说明 |
|---:|---:|---|---|---|
| 0 | 1 | header | u8 | 恒 `0x5C` |
| 1 | 1 | game_progress | u8 | 比赛阶段 |
| 2 | 2 | stage_remain_time | u16 LE | 当前阶段剩余时间（秒） |
| 4 | 2 | checksum | u16 LE | CRC16 |

**0x5D 机器人状态（10B）**

| offset | 长度 | 字段 | 类型 | 说明 |
|---:|---:|---|---|---|
| 0 | 1 | header | u8 | 恒 `0x5D` |
| 1 | 1 | robot_id | u8 | 本机机器人 ID |
| 2 | 2 | current_hp | u16 LE | 当前血量 |
| 4 | 2 | shooter_heat | u16 LE | 射击热量 |
| 6 | 1 | team_color | u8 | 己方颜色，0=红 1=蓝 |
| 7 | 1 | is_attacked | u8 | 是否被攻击，0/1 |
| 8 | 2 | checksum | u16 LE | CRC16 |

### 2.2 C struct（直接抄进 `gimbal/Task/Usart_task.h`）

放在现有 `SendPacketVision_s` 后面即可，写法保持一致（`__attribute__((packed))`，
`uint16_t checksum` 尾随）。

```c
// 0x5B 全场机器人血量（35B）
typedef struct
{
    uint8_t  header;             // 0x5B
    uint16_t red_1_robot_hp;     // 红方英雄
    uint16_t red_2_robot_hp;     // 红方工程
    uint16_t red_3_robot_hp;     // 红方 3 号步兵
    uint16_t red_4_robot_hp;     // 红方 4 号步兵
    uint16_t red_5_robot_hp;     // 红方 5 号步兵
    uint16_t red_7_robot_hp;     // 红方哨兵
    uint16_t red_outpost_hp;     // 红方前哨站
    uint16_t red_base_hp;        // 红方基地
    uint16_t blue_1_robot_hp;    // 蓝方英雄
    uint16_t blue_2_robot_hp;    // 蓝方工程
    uint16_t blue_3_robot_hp;    // 蓝方 3 号步兵
    uint16_t blue_4_robot_hp;    // 蓝方 4 号步兵
    uint16_t blue_5_robot_hp;    // 蓝方 5 号步兵
    uint16_t blue_7_robot_hp;    // 蓝方哨兵
    uint16_t blue_outpost_hp;    // 蓝方前哨站
    uint16_t blue_base_hp;       // 蓝方基地
    uint16_t checksum;           // CRC16 低字节在前
} __attribute__((packed)) SendPacketAllRobotHP_s;

// 0x5C 比赛状态（6B）
typedef struct
{
    uint8_t  header;             // 0x5C
    uint8_t  game_progress;      // 比赛阶段
    uint16_t stage_remain_time;  // 当前阶段剩余时间（秒）
    uint16_t checksum;           // CRC16 低字节在前
} __attribute__((packed)) SendPacketGameStatus_s;

// 0x5D 机器人状态（10B）
typedef struct
{
    uint8_t  header;             // 0x5D
    uint8_t  robot_id;           // 本机机器人 ID
    uint16_t current_hp;         // 当前血量
    uint16_t shooter_heat;       // 射击热量
    uint8_t  team_color;         // 己方颜色 0=红 1=蓝
    uint8_t  is_attacked;        // 是否被攻击 0/1
    uint16_t checksum;           // CRC16 低字节在前
} __attribute__((packed)) SendPacketRobotStatus_s;
```

### 2.3 数据源（从裁判系统已解析结构里取）

裁判系统解析结果在全局变量 `Referee_System_Info`（`Referee_System.c` 第 29 行实际定义）。
⚠️ 坑：`Referee_System.h` 第 616 行的 extern 声明写的是 `Referee_Info`，与实际定义的
`Referee_System_Info` 对不上（历史遗留，全工程只有这一处 `Referee_Info` 声明、无任何
定义）。照 `.c` 里实际定义的 `Referee_System_Info` 用，否则链接报
`undefined reference to Referee_Info`。更稳妥：把头文件 616 行的 extern 名字改对
（`Referee_Info` → `Referee_System_Info`）。逐字段映射如下：

**0x5B ← `Referee_System_Info.game_robot_HP`（`game_robot_HP_t`）**

⚠️ 注意三个坑：裁判结构体字段名是**大写 `HP`**（`red_1_robot_HP`）；结构体里
第 5 个字段叫 `red_reserved`，它**就是 5 号步兵的血量**（DJI 例程的命名），直接
映射到帧里的 `red_5_robot_hp`，不要跳过、不要填 0。

| 帧字段 | 数据源（裁判结构体） |
|---|---|
| red_1_robot_hp | `Referee_System_Info.game_robot_HP.red_1_robot_HP` |
| red_2_robot_hp | `Referee_System_Info.game_robot_HP.red_2_robot_HP` |
| red_3_robot_hp | `Referee_System_Info.game_robot_HP.red_3_robot_HP` |
| red_4_robot_hp | `Referee_System_Info.game_robot_HP.red_4_robot_HP` |
| red_5_robot_hp | `Referee_System_Info.game_robot_HP.red_reserved` |
| red_7_robot_hp | `Referee_System_Info.game_robot_HP.red_7_robot_HP` |
| red_outpost_hp | `Referee_System_Info.game_robot_HP.red_outpost_HP` |
| red_base_hp | `Referee_System_Info.game_robot_HP.red_base_HP` |
| blue_* 各字段 | 对应 `Referee_System_Info.game_robot_HP.blue_*`（含 `blue_reserved` → `blue_5_robot_hp`） |

**0x5C ← `Referee_System_Info.game_status`（`game_status_t`）**

| 帧字段 | 数据源 |
|---|---|
| game_progress | `Referee_System_Info.game_status.game_progress`（这是 4-bit 位域，值域 0-15，直接赋值给 u8 即可） |
| stage_remain_time | `Referee_System_Info.game_status.stage_remain_time`（u16，直接赋值） |

**0x5D ← `Referee_System_Info.robot_status` / `power_heat_data` / `get_team_color()`**

| 帧字段 | 数据源 | 备注 |
|---|---|---|
| robot_id | `Referee_System_Info.robot_status.robot_id` | u8 直接赋值 |
| current_hp | `Referee_System_Info.robot_status.current_HP` | 注意字段名大写 `HP` |
| shooter_heat | `Referee_System_Info.power_heat_data.shooter_17mm_1_barrel_heat` | 默认 17mm 1 号枪管热量；按实际枪管选（`shooter_17mm_2_barrel_heat` / `shooter_42mm_barrel_heat`），PC 只透传不挑剔 |
| team_color | `get_team_color()` | 见下方说明 |
| is_attacked | 受击标志 | 见下方说明 |

- `get_team_color()`（`gimbal/application/can_board_msg.c` 第 233 行）返回
  `0=红 / 1=蓝 / 2=队伍判断异常`。帧里 PC 期望 `0=红 1=蓝`。`==2` 时建议回退
  `PRESET_SELF_COLOR`（`Usart_task.h` 第 4 行），与 `usb_send_vision` 里
  `detect_color` 的异常处理口径一致，具体回退值由电控确认。
- `is_attacked`：裁判结构体里没有现成的 bool，只有 `hurt_data_t`
  （0x0206 受击数据，`Referee_System_Info.hurt_data`）。可监测 0x0206 更新时间，在
  时间窗内置 1 否则清 0；初期先固定发 0 也可接受，PC 侧不强依赖此位。

### 2.4 挂点建议（照抄 `usb_send_vision` 的写法）

`usb_send_vision`（`Usart_task.c` 第 161-184 行）是现成样板：填 struct → 追加
CRC → `memcpy` 进 `usb_tx_buf` → `usb_send_data()` → `CDC_Transmit_HS`。三个
referee 帧照抄即可。分四步：

1. **加 struct**：见 §2.2，放进 `Usart_task.h`。
2. **加全局实例**：在 `Usart_task.c` 第 39 行 `SendPacketVision_s SendPacketVision;`
   附近加三行：
   ```c
   SendPacketAllRobotHP_s SendPacketAllRobotHP;
   SendPacketGameStatus_s  SendPacketGameStatus;
   SendPacketRobotStatus_s SendPacketRobotStatus;
   ```
3. **加发送函数**：在 `usb_send_vision` 后面加三个函数（以 0x5C 为例，其余照套）：
   ```c
   static void usb_send_game_status(uint8_t t)
   {
       if (usb_send_duration.game_status < t)
       {
           usb_send_duration.game_status++;
           return;
       }
       usb_send_duration.game_status = 0;

       SendPacketGameStatus.header = SET_OUTPUT_GameStatus_HEDER;
       SendPacketGameStatus.game_progress      = Referee_System_Info.game_status.game_progress;
       SendPacketGameStatus.stage_remain_time  = Referee_System_Info.game_status.stage_remain_time;

       append_CRC16_check_sum((uint8_t *)&SendPacketGameStatus, sizeof(SendPacketGameStatus));
       memcpy(usb_tx_buf, &SendPacketGameStatus, sizeof(SendPacketGameStatus));
       usb_send_data(sizeof(SendPacketGameStatus));
   }
   ```
   `usb_send_duration_t`（`Usart_task.h` 第 10-15 行）里 `all_robot_hp` /
   `game_status` / `robot_status` 三个分频字段**已经存在**，直接用，不用改结构。
4. **调用**：在 `Usart_task` 的 `while(1)` 里、`switch (USB_SEND_MODE)` 之后追加
   （`OUTPUT_VISION_MODE` 发送 0x5A 的同时一起发 referee）：
   ```c
   usb_send_all_robot_hp(100);
   usb_send_game_status(103);
   usb_send_robot_status(106);
   ```

### 2.5 发送节奏

- 建议 100ms（10Hz）左右。任务周期是 1ms（`xPeriod_INS = pdMS_TO_TICKS(1)`），
  `t=100` 即每 100ms 发一次。
- PC 侧 referee 帧是「只取最新值」（LatestChannel 语义），**没有硬性频率要求**，
  10Hz 足够；也可以改成「裁判数据更新时触发」（在 `Referee_System_Frame_Update`
  里置脏标志再发），两者都行。
- 三个帧的 `t` 建议错开几 ms（如 100 / 103 / 106），避免同一拍三帧连续调
  `CDC_Transmit_HS` 互踩。`usb_send_data` 不检查返回值，`CDC_Transmit_HS` 在
  上一帧还没发完时会返回 `USBD_BUSY` 并丢帧，错峰能显著降低丢帧率。

### 2.6 数据源前提（重要，二选一由电控定）

裁判数据当前在云台板上**拿不到**：`gimbal/BSP/bsp_uart.c` 第 31 行
`#define USART1_RX_Switch 1`，USART1 被切到 921600 图传模式
（`USART1_RX_Switch = 1` 表示图传），`Referee_System_Frame_Update` 不跑，
`Referee_System_Info` 不会更新。

两条路，选一条并同步告诉 PC 侧（PC 不关心来源，只收三帧）：

- **A. 切回裁判模式**：`USART1_RX_Switch` 改为 0，USART1 恢复裁判系统串口，
  `Referee_System_Info` 正常更新，§2.3 全部字段可用。代价：图传不可用。
- **B. 从底盘板经 FDCAN 拿**：`gimbal/application/can_board_msg.h` 已有
  `REFEREE_SYSTEM_INFO_SEND 0x70` 帧，结构体 `Shoot_Referee_System_info` 目前只含
  `{ robot_id, shoot_heat, shoot_buffer, chassis_power_limit }`（`Board_InterComm_Recv.referee_info`）。
  注意它**只覆盖 0x5D 的 `robot_id` 和 `shooter_heat` 两个字段**，`current_hp`、
  `team_color`、以及 0x5B / 0x5C 全帧都还需要底盘扩展转发或本板自行解析裁判系统，
  否则这些字段只能填 0。

---

## 3. 需求 2【建议修】0xA6 校验 CRC 窗口 bug

`Usart_task.c` 第 243 行：

```c
uint8_t crc_ok = verify_CRC16_check_sum((uint8_t *)usb_rx_buf, sizeof(ReceivedPacketGimbalCmd_s));
```

`ReceivedPacketGimbalCmd_s`（`Usart_task.h` 第 39-50 行）是 22B：

| offset | 字段 | 长度 |
|---:|---|---:|
| 0 | header | 1 |
| 1 | pitch_type | 1 |
| 2 | yaw_type | 1 |
| 3 | pitch_position (float) | 4 |
| 7 | yaw_position (float) | 4 |
| 11 | pitch_velocity (float) | 4 |
| 15 | yaw_velocity (float) | 4 |
| 19 | checksum | 2 |
| 21 | data_valid | 1 |

DJI 的 `verify_CRC16_check_sum(buf, len)` 语义是：对 `buf[0 .. len-3]` 算 CRC，
拿 `buf[len-2]`（低字节）和 `buf[len-1]`（高字节）当期望值比对。传 22 进去，就会：

- 对 `buf[0 .. 19]`（**含 checksum 的低字节**）算 CRC；
- 拿 `buf[20]`（checksum 高字节）和 `buf[21]`（`data_valid`）当期望值。

数学上永远过不了，这个 0xA6 云台指令帧实际上收不进来。

**修法（二选一）**：

- **A. 最小改动（推荐）**：把校验长度改成 21，让 CRC 覆盖到 checksum 为止：
  ```c
  uint8_t crc_ok = verify_CRC16_check_sum((uint8_t *)usb_rx_buf, 21);
  ```
  前提是发送端也用 `append_CRC16_check_sum(buf, 21)`（checksum 只覆盖前 19 字节，
  写在第 19-20 字节）。`data_valid` 是接收端本地标志，本来就不该参与线上 CRC。
- **B. 改结构顺序**：把 `data_valid` 挪到 `checksum` **之前**（offset 19），
  `checksum` 变成第 20-21 字节，然后收发两端都用 22B 全帧
  `append/verify(..., 22)`。发送端和接收端都要同步改。

任选其一，与发送端（弹道解算侧）保持一致即可。

**附注**：PC 侧的 0xA6 是 24B 大符指令帧（`SendPacketRune`），与本板 22B 云台
指令帧**同帧头、不同帧体**。本车 PC 侧大符路径关闭（真实硬件不会发 0xA6），
暂无冲突；未来本车要跑大符，需先重新规划 0xA6 的归属，届时另议。

---

## 4. 需求 3【可选，本车不需要】0x5E gimbal_state 帧

**24B**，供 PC 侧后相机盲跟硬门控使用。本车无后相机，用不到，留档给未来要上
后相机的车。PC 侧解析已就绪（`ReceiveDecoder` 的 `gimbal_state` 通道 + rx stats
里 `0x5E=` 计数），MCU 侧目前无 0x5E 宏和发送代码。

| offset | 长度 | 字段 | 类型 | 说明 |
|---:|---:|---|---|---|
| 0 | 1 | header | u8 | 恒 `0x5E` |
| 1 | 1 | bitfield | u8 | bit0 = `small_yaw_ready`，bit1-7 保留填 0 |
| 2 | 4 | roll | f32 LE | |
| 6 | 4 | pitch | f32 LE | |
| 10 | 4 | small_yaw_abs | f32 LE | 小陀螺绝对角度 |
| 14 | 4 | big_yaw_abs | f32 LE | 大陀螺绝对角度 |
| 18 | 4 | small_yaw_rel | f32 LE | 小陀螺相对角度 |
| 22 | 2 | checksum | u16 LE | CRC16 |

```c
// 0x5E 云台状态（24B，未来上后相机的车才用）
typedef struct
{
    uint8_t  header;             // 0x5E
    uint8_t  small_yaw_ready : 1;
    uint8_t  reserved : 7;
    float    roll;
    float    pitch;
    float    small_yaw_abs;
    float    big_yaw_abs;
    float    small_yaw_rel;
    uint16_t checksum;
} __attribute__((packed)) SendPacketGimbalState_s;
```

将来要发时，照 §2.4 的 `usb_send_vision` 模式加发送函数，并给
`usb_send_duration_t` 加一个 `gimbal_state` 分频字段（当前没有）。

---

## 5. 验收方法

### 5.1 PC 侧自备（电控不用跑，但双端对拍以它为准）

- PC 侧已有 0xA5 手推 48B golden 逐字节比对测试
  （`tests/tx_encode_test.cpp` 的 `VisionGoldenBytesHandDerived48B`），17 项 ctest
  全绿。命令：
  ```bash
  ctest --test-dir build --output-on-failure
  ```
- PC 侧 parser 认 `0x5A / 0x5E / 0x5B / 0x5C / 0x5D` 五个帧头（`packet.hpp` +
  `parser.hpp` 的 `Packet` variant），CRC 不过的帧自动丢弃并重同步。

### 5.2 0xA5 双端对拍（MCU 接收路径）

1. PC 侧切 profile：`scripts/use_profile.sh debug_sim_no_serial`。该 profile 用
   Mock 提供已知姿态 + 合成帧，整链 `Mock → DebugCameraSource → ThunderDetector →
   TrackerManager → PlannerControl → SendEncoder` 零硬件跑通，`SendEncoder` 仍经
   真实串口 `/dev/ttyACM0` 发 0xA5。
2. MCU 侧在 `usb_receive_vision`（`Usart_task.c` 第 284 行）里加 printf 打印解析
   结果（参照第 252 行注释掉的 printf 写法），核对 `tracking / id / armors_num /
   11 个 float` 与 CRC 通过率。
3. 期望：CRC 全过，字段与 PC 侧编码一致。切换 dialect 前后，`id`/`armors_num`
   位域按 §0.1 变化，属预期。

### 5.3 referee 帧手拼验证（PC 解析路径，先于固件完成即可做）

PC 的 `ReceiveDecoder` 只认字节流、不认来源，所以可以先用串口助手手拼三帧喂进
PC 串口，验证 PC 侧解析，不必等 MCU 固件写好。

- 工具：LJW 串口助手（固件已集成其协议，见 `Usart_task.c` 第 129 行，
  https://gitee.com/SMBU-POLARBEAR/Serial_Port_Assistant），或任意能发 hex 字节的
  串口工具。
- 观察点：PC 侧日志 `[ReceiveDecoder] rx stats: ... 0x5B=N 0x5C=N 0x5D=N`，对应
  计数器随帧数增长即通过。
- 现成测试帧（含正确 CRC，直接抄 §5.4）。

### 5.4 现成测试帧（帧字节已含 CRC，可整帧粘贴）

**0x5A（PC→MCU，warehouse 方言）48B，期望解析 tracking=1 / id=6 / armors_num=4 / x..dz=1.0..11.0**：

```
A5 4D 00 00 80 3F 00 00 00 40 00 00 40 40 00 00 80 40 00 00 A0 40 00 00 C0 40 00 00 E0 40 00 00 00 41 00 00 10 41 00 00 20 41 00 00 30 41 33 A9
```

（同载荷、401 旧方言版本为 `A5 9B ... 1C 44`，即 PC 侧 `tx_encode_test.cpp` 的
golden；用于对照位域差异，不用于仓库 dialect 验收。）

**0x5B（35B），期望解析红蓝双方 1/2/3/4/5/7/outpost/base = 600,400,400,400,400,400,1500,5000**：

```
5B 58 02 90 01 90 01 90 01 90 01 90 01 DC 05 88 13 58 02 90 01 90 01 90 01 90 01 90 01 DC 05 88 13 42 B9
```

**0x5C（6B），期望解析 game_progress=3 / stage_remain_time=275**：

```
5C 03 13 01 17 00
```

**0x5D（10B），期望解析 robot_id=107 / current_hp=400 / shooter_heat=100 / team_color=1(蓝) / is_attacked=0**：

```
5D 6B 90 01 64 00 01 00 59 94
```

**0x5E（24B，可选），期望解析 small_yaw_ready=1 / 五个 float 全 0**：

```
5E 01 00 00 00 00 00 00 00 00 00 00 00 00 00 00 00 00 00 00 00 00 74 5F
```

以上 CRC 均用板上 DJI 算法（反射 0x8408 / init 0xFFFF）算得，且逐帧自校验通过
（`crc_lo | crc_hi<<8 == 重算值`）。

### 5.5 上车前最后核对

referee 三帧连上真机后，PC 侧日志应同时看到 `rx stats` 的 0x5B/0x5C/0x5D 计数
稳定增长，且 0x5A 计数正常（0x5A 发送不受 referee 改动影响）。
