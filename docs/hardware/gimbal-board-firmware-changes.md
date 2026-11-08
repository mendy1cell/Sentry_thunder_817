# 云台板（下位机）固件修改清单

适用工程：`~/VSG/down/thunder_sentry_new404`（云台板，USB 连上位机）。底盘板 `thunder_sentry_new430 - chassic` 不需要改。

这份文档记录 2026-11-07 到 11-08 调试导航时，在上位机侧**临时补偿**掉的固件问题，以及怎么在固件里永久修好。固件改完后，上位机的临时补偿要撤掉（见第 5 节）。

> 本文的代码改动我没有在 Keil 里编译过（这台机器上没有 ARM 工具链），所有代码都是对照现有源码写的。烧录前请先编译，并按第 4 节在抬起车轮的情况下测试。

## 0. 总览

| 编号 | 文件 | 改什么 | 必要性 |
|---|---|---|---|
| 1 | `application/chassis_task.c` | 自动模式的速度轴约定，去掉 0.2 倍系数 | **必须** |
| 2 | `Src/usbd_cdc_if.c`、`Inc/usbd_cdc_if.h`、`application/usb_task.c/.h`、`application/detect_task.c`、`application/chassis_task.c` | 上位机停发指令后底盘要停下来 | **强烈建议（安全）** |
| 3 | 无固件改动 | 小陀螺转速的残留值 | 上位机待办，见 3 节 |

**改之前先 `git commit`。** 这个工程现在有大量未提交的改动（`git status` 里 `application/` 下一大批文件），先提交一次才有可回退的点。

---

## 1. 自动模式的速度轴约定和 0.2 倍系数（必须）

### 1.1 现象和证据

- 在 RViz 里点正前方的目标，车向**左**走。
- 车的实际速度只有指令的约 20%。

测量结果：

| 项目 | 结果 | 方法 |
|---|---|---|
| 方向 | 指令和实际位移的夹角约 +90°（98°、91°） | `nav_spin_163649` 里位移最大的两个窗口 |
| 方向（补偿后） | 偏差在 -14° 到 +26° 之间波动，没有系统性 90° | `nav_ok_174730` |
| 速度 | 实际/指令 ≈ 0.17，误差约 ±0.2，只能确认不是 1.0 | 用 IMU 向心加速度独立于 LIO 测量 |
| 速度（补偿后） | 实际/指令 = 0.76 到 0.90 | `nav_ok_174730` |

### 1.2 原因

`application/chassis_task.h:35-38`（注释里写着"实测"）：

```c
#define CHASSIS_X_CHANNEL 0  // vx：SBUS 通道 0（右摇杆横向），实测 vx 对应车体左右
#define CHASSIS_Y_CHANNEL 1  // vy：SBUS 通道 1（右摇杆纵向），实测 vy 对应车体前后
```

再加上 `chassis_task.c` 里遥控的符号：`vx_set_channel = CHASSIS_VX_RC_SIGN(-1) * ch0 * SEN`，`vy_set_channel = ch1 * (-SEN)`。摇杆往右推 `vx` 为负，往前推 `vy` 为负，所以这台车的底盘约定是：

- `+vx` = 车体**左**
- `-vy` = 车体**前**（`+vy` = 后）

而上位机（ROS，REP-103）是 `x` 向前、`y` 向左。自动模式却直接把 `linear_x` 当 `vx`、`linear_y` 当 `vy`，所以"向前"变成"向左"。这是一个纯旋转：`(x, y) → (y, −x)`，没有镜像。

0.2 倍系数：git 提交版本里是 1.0，工作区未提交的改动把它改成了 0.2。

### 1.3 改动

`application/chassis_task.c`，`chassis_set_contorl()` 里 `CHASSIS_VECTOR_NO_FOLLOW_YAW` 分支（约 539 到 540 行）。

改前：
```c
            vx_set = 0.2f * Navigation_speed_set->linear_x;
            vy_set = 0.2f * Navigation_speed_set->linear_y;
```

改后：
```c
            /* 上位机是 ROS 约定: linear_x 向前, linear_y 向左。
             * 本车底盘约定: +vx 向左, -vy 向前 (见 chassis_task.h 的通道注释和遥控映射)。
             * 速度 1:1，不再缩放；限速由上位机 robot profile 保证 (当前 0.5 m/s)。 */
            vx_set = Navigation_speed_set->linear_y;
            vy_set = -Navigation_speed_set->linear_x;
```

### 1.4 为什么不会影响后面的计算

紧接着的 `chassis_rotate_cmd_by_gimbal_yaw(vx_set, vy_set, ...)` 把 `(vx, vy)` 按云台相对底盘的角度做二维旋转。把坐标轴先换算再旋转，和先旋转再换算是等价的（两个都是旋转，可交换）。遥控的"跟随云台"模式走的是同一个旋转函数，并且遥控驾驶是对的，所以这个旋转的符号和零点已经被验证过，**不需要改**。

### 1.5 注意

- 去掉 0.2 之后，同样的指令车会快 5 倍。上位机的限速（profile 里 `chassis.max_linear_speed = 0.5`）仍然有效，第一次测试请保持这个上限。
- 起步加速和舵轮转向时的速度对齐缩放（`CHASSIS_STEER_ALIGN_SCALE_ENABLE`）会让实际速度略低于指令，补偿后实测是指令的 0.76 到 0.90，这是正常的。

---

## 2. 上位机停发指令后，底盘要停下来（强烈建议）

### 2.1 问题

`application/usb_task.c` 的 `usb_receive()` 每 1 ms 调用一次 `CDC_Receive_FS(usb_rx_buf, &len)`，然后**不管有没有新数据**就按 `usb_rx_buf[0]` 解析缓冲区里的旧包。缓冲区不会被清空，所以最后一包有效数据会被当作新数据反复解析，每次都调用 `detect_hook(USB_TOE)`，`USB_TOE` 永远不会掉线。

后果（按代码推断，没有在车上试过）：上位机崩溃、USB 线被干扰断开（2026-11-07 18:40 内核日志出现过 `disabled by hub (EMI?)`）或者导航进程被杀，下位机会**一直按最后收到的速度走**，直到遥控器切档。`chassis_task.c` 里本来就有 `if (toe_is_error(USB_TOE)) → 速度清零` 的保护，但因为上面的原因永远触发不了。

上位机 bridge 在 200 ms 收不到指令时会发一个零速，但上位机本身挂了就发不出来。

### 2.2 改动 2a：只解析新收到的包

**`Src/usbd_cdc_if.c`**

`USER CODE BEGIN PRIVATE_VARIABLES` 段（约 101 到 103 行）改成：
```c
/* USER CODE BEGIN PRIVATE_VARIABLES */
/* 每收到一包 USB OUT 数据加 1，只在 USB 中断里的 CDC_Receive_FS 中递增。
 * usb_task 据此判断是否有新数据，避免反复解析缓冲区里的旧包。 */
static volatile uint32_t cdc_rx_packet_count = 0U;
/* USER CODE END PRIVATE_VARIABLES */
```

`CDC_Receive_FS` 的 `USER CODE BEGIN 6` 段（约 265 到 269 行）改成：
```c
  /* USER CODE BEGIN 6 */
  cdc_rx_packet_count++;
  USBD_CDC_SetRxBuffer(&hUsbDeviceFS, &Buf[0]);
  USBD_CDC_ReceivePacket(&hUsbDeviceFS);
  return (USBD_OK);
  /* USER CODE END 6 */
```

`USER CODE BEGIN PRIVATE_FUNCTIONS_IMPLEMENTATION` 段（约 297 到 299 行）改成：
```c
/* USER CODE BEGIN PRIVATE_FUNCTIONS_IMPLEMENTATION */
/* 把接收缓冲区指向 buf 并重新使能 OUT 端点 (usb_task 每周期调用)。
 * 行为与原来 usb_task 直接调用 CDC_Receive_FS 相同，但不计入收包计数。 */
void CDC_Arm_Receive_FS(uint8_t *buf)
{
  if (hUsbDeviceFS.pClassData == NULL)
  {
    return; /* 还没枚举完成 */
  }
  USBD_CDC_SetRxBuffer(&hUsbDeviceFS, buf);
  USBD_CDC_ReceivePacket(&hUsbDeviceFS);
}

/* 返回累计收到的 USB OUT 数据包数量 */
uint32_t CDC_Get_Rx_Packet_Count(void)
{
  return cdc_rx_packet_count;
}
/* USER CODE END PRIVATE_FUNCTIONS_IMPLEMENTATION */
```

**`Inc/usbd_cdc_if.h`**，`USER CODE BEGIN EXPORTED_FUNCTIONS` 段（约 109 到 111 行）改成：
```c
/* USER CODE BEGIN EXPORTED_FUNCTIONS */
void CDC_Arm_Receive_FS(uint8_t *buf);
uint32_t CDC_Get_Rx_Packet_Count(void);
/* USER CODE END EXPORTED_FUNCTIONS */
```

**`application/usb_task.c`**，`usb_receive()`（约 208 到 212 行）。

改前：
```c
static void usb_receive(void)
{
    uint32_t len = USB_RECEIVE_LEN;
    CDC_Receive_FS(usb_rx_buf, &len); // Read data into the buffer
    uint8_t receive_ok = 0;

    switch (usb_rx_buf[0])
```
改后：
```c
static void usb_receive(void)
{
    static uint32_t handled_rx_count = 0U;
    uint32_t rx_count;
    uint8_t receive_ok = 0;

    CDC_Arm_Receive_FS(usb_rx_buf); // 让后续数据写入 usb_rx_buf

    // 只解析新收到的包。缓冲区不会被清空，若每周期都解析，最后一个有效包会被
    // 反复当成新数据，USB_TOE 永远不会离线。
    rx_count = CDC_Get_Rx_Packet_Count();
    if (rx_count == handled_rx_count)
    {
        return;
    }
    handled_rx_count = rx_count;

    switch (usb_rx_buf[0])
```
`USB_RECEIVE_LEN` 宏之后不再被使用，编译会有一个未使用警告，可以忽略或删除。

### 2.3 改动 2b：`USB_TOE` 离线时间

`application/detect_task.c` 约 321 行：

```c
            {30, 10, 16},   //usb
```
改成：
```c
            {100, 10, 16},  //usb  离线 100 ms (上位机指令 >=50 Hz，30 ms 太紧)
```

### 2.4 改动 2c：导航速度单独判断是否新鲜

`USB_TOE` 会被任何有效的包（自瞄、打符、扫描状态）刷新。如果导航进程挂了而视觉进程还在发包，`USB_TOE` 仍然在线，底盘会一直保持最后一个导航速度。所以单独记录导航速度包的到达时间。

**`application/usb_task.c`**，在 `ReceivedPacketTwist_s ReceivedPacketTwist;` 那一行（约 126 行）下面加：
```c
static volatile uint32_t nav_twist_last_rx_ms = 0U;
static volatile uint8_t nav_twist_ever_received = 0U;
```

把 `usb_receive_navigation()`（约 498 到 506 行）改成：
```c
static uint8_t usb_receive_navigation(void)
{
    uint8_t crc_ok = verify_CRC16_check_sum((uint8_t *)usb_rx_buf, sizeof(ReceivedPacketTwist_s));
    if (crc_ok)
    {
        memcpy(&ReceivedPacketTwist, usb_rx_buf, sizeof(ReceivedPacketTwist_s));
        nav_twist_last_rx_ms = xTaskGetTickCount();
        nav_twist_ever_received = 1U;
    }
    return crc_ok;
}

/* 最近 timeout_ms 内是否收到过新的导航速度包 (依赖 2a: 只解析新包) */
uint8_t nav_twist_is_fresh(uint32_t timeout_ms)
{
    return (nav_twist_ever_received != 0U) &&
           ((uint32_t)(xTaskGetTickCount() - nav_twist_last_rx_ms) <= timeout_ms);
}
```

**`application/usb_task.h`**，函数声明区加一行：
```c
uint8_t nav_twist_is_fresh(uint32_t timeout_ms);
```

**`application/chassis_task.c`**，`CHASSIS_VECTOR_NO_FOLLOW_YAW` 分支开头（约 517 行）：

改前：
```c
        if (toe_is_error(USB_TOE))
```
改后：
```c
        if (toe_is_error(USB_TOE) || !nav_twist_is_fresh(200U))
```
200 ms 和上位机 bridge 的看门狗一致。导航进程在运行时，`fake_vel_transform` 即使没有目标也会以约 50 Hz 发零速，所以只要上位机活着，这个判断就会通过。

### 2.5 副作用和需要知道的

- 底盘停下之后，`wz` 也会清零（原有逻辑）。USB 恢复后，`ReceivedScanStatus` 里**旧的小陀螺转速还在**，会重新生效，直到上位机再发一帧 0xA3。见第 3 节。
- 如果上位机偶尔 200 ms 内没有任何导航速度，车会停一下，然后在下一帧到达时继续，这是预期行为。

---

## 3. 小陀螺转速的残留值（上位机待办，固件不用改）

`usb_task.c` 里 `ReceivedScanStatus` 保存的是**最后一次**收到的 0xA3 包，上位机重启不会清掉它。如果哪次测试发过非零的小陀螺转速，下位机会一直带着它，直到再发一帧新值或者断电。

固件侧的处理已经包含在第 2 节里（上位机掉线时 `chassis_task.c` 把速度和转速都清零）。上位机侧还有一项我**还没有做**的事：bridge 启动时，以及看门狗触发时，发一帧零转速的 0xA3 包。需要的话告诉我。

---

## 4. 烧录前后的检查

### 4.1 烧录前

1. `git commit` 当前工作区。
2. 编译通过（`MDK-ARM/standard_robot.uvprojx`），没有新增 error。
3. 想要回退到改动前的文件：`~/mcu_backup_20261107/` 里有 2026-11-07 的备份（`chassis_task.c`、`detect_task.c`、`usb_task.c/.h`、`usbd_cdc_if.c/.h`）。

### 4.2 烧录后：车轮抬起，不着地

| 测试 | 做法 | 预期 |
|---|---|---|
| 掉线保护（改动 2） | 遥控器拨自动档，上位机导航运行中给一个目标让轮子转；然后 `Ctrl-C` 杀掉整个导航 | 轮子在约 0.2 到 0.3 秒内停转（改动前会一直转） |
| 拔线 | 轮子转的时候拔下 USB 线 | 同样约 0.3 秒内停转 |
| 恢复 | 重新插上，重启导航 | 不会自己乱转 |

### 4.3 烧录后：车着地，空旷地面

**上位机用不带补偿参数的命令启动**（见第 5 节）。

| 测试 | 预期 |
|---|---|
| bridge 日志 | **没有** `chassis calibration ACTIVE` |
| 在 RViz 里点正前方 2 米的目标 | 车朝目标走，不再向左 |
| 点左前方的目标 | 车朝左前方走 |
| 日志 | 出现 `Goal succeeded` |
| 实际速度 | 约为指令速度的 0.8 到 0.9 |

可以用录包来量：录 `/control/chassis_cmd_vel /localization/odometry /gimbal_state /tf_static`，让我分析"实际/指令"速度比和方向偏差。

---

## 5. 上位机在固件改好之后要做的

当前上位机的临时补偿是 bridge 的两个启动参数（`navigation/hero2025_nav_bringup/launch/modes_launch.py`，实现在 `common/sentry_hardware_bridge/include/sentry_hardware_bridge/chassis_calibration.hpp`）：

```
chassis_linear_gain:=5.0 chassis_axis_rotation_deg:=-90.0
```

固件改好后：

1. **启动命令里去掉这两个参数。** 它们的默认值就是不补偿（1.0 和 0°），不需要改任何代码。如果忘了去掉，车会快 5 倍并且横着走。
2. 用 bridge 日志确认：没有 `chassis calibration ACTIVE` 这一行。
3. 速度上限：profile 里的 `chassis.max_linear_speed`（`sentry27_onsite.yaml`，现在 0.5 m/s）继续有效。以后要提高上限，下面三处**一起**改：
   - `robot_profiles/sentry27_onsite.yaml` 的 `chassis.max_linear_speed`
   - `config/nav2_params.yaml` 里 MPC 的 `FollowPath.max_velocity`
   - `config/nav2_params.yaml` 里 MINCO 的 `max_vel`

   不同步改的话，MPC 内部记住的指令会涨到比下游允许的更大，转向时反应变慢。

---

## 附：已经核对过、不需要改的

- **数据包格式**：0xA3/0xA4/0xA5/0xA6 下行和 0x5A 到 0x5E 上行的字段布局，上下位机一致。
- **小陀螺模式位**：0xA3 第 2 字节的 bit1（`chassis_spin_mode`），固件已经支持，上位机现在会发。
- **云台相对底盘角度的旋转**（`chassis_rotate_cmd_by_gimbal_yaw`）：遥控驾驶验证过符号和零点，不用改。
- **云台和底盘板之间的串口帧**：收发代码对得上。
- **云台巡逻**：固件里是编译期固定开启的（`gimbal_task.h` 的 `YAW_PATROL_ENABLE`、`BIG_YAW_PATROL_RATE` 58°/s）。0xA3 里的 `stop_gimbal_scan` 字段固件**没有任何地方读取**，上位机无法通过它停止云台扫描。你需要扫描一直开着，所以这里不改；如果以后想让上位机控制扫描，需要在 `gimbal_task.c` 的 `#if YAW_PATROL_ENABLE` 附近加运行时判断。
