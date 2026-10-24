# 导航实车测试指引

> 仿真已验证:gz 雷达 → super_lio → dog_map → nav2(MPC+MINCO)全链路
> 闭环到点(3 cm 精度)。本文是同一链路上实车的分阶段验证计划。
> 独立入口文档:启动矩阵见 `STARTUP.md`;冷启动重定位操作细节见
> `docs/deployment/relocalization.md`;profile 门禁见
> `docs/deployment/sentry27-bringup.md`。本文只讲"测什么、怎么判、
> 失败了看哪"。

---

## 0. 上车前必做的流程与代码准备

**流程门禁**(不通过,`hardware_smoke`/`integrated` 在开串口前拒绝启动):

1. 补齐 `sentry27.yaml` 七项实车事实(firmware/串口/看门狗/时间同步/
   相机外参),`python3 scripts/validate_robot_profile.py <profile>`
   必须 exit 0。缺项清单见 `docs/deployment/sentry27-bringup.md`。
2. 实测看门狗超时填入 profile 时,取"实测值 × 0.5"量级,宁可保守。

**代码侧已知未爆弹**(仿真里踩过;其中 1、2 已在导航栈修缮
nav-stack-repair 中修复并带契约门禁,3 仍开放,带着认知上车):

1. **已修复**——实车 `nav2_params.yaml` 的 `plugin_lib_names` 曾列着
   48 个 nav2 自带 BT 插件(nav2 1.3.12 启动时自动注册,参数再列一遍
   会双重注册,bt_navigator 直接起不来)。已对齐 sim 版:只留
   `pb_is_stuck_condition_bt_node`,并由 parity 测试钉死两份配置一致。
2. **已修复**——同文件 `default_server_timfeout: 100` 拼写错误(100 ms
   在实车负载下必超时)已改为 `default_server_timeout: 1000`。
3. **仍开放**——行为树外层
   `navigate_to_pose_w_replanning_and_recovery.xml` 的
   `number_of_retries="150"`:规划失败会空转重试近 4 分钟且 controller
   攥着旧轨迹继续跑——实车上是真车乱跑。建议 3~6,可等实车数据后再
   定,但要带着这个认知上车。

---

## 1. 阶段一:定位(一切的前提)

**目的**:验证 super_lio 在真雷达噪声、真底盘震动下不漂。

```bash
ros2 launch hero2025_nav_bringup modes_launch.py mode:=super_lio
ros2 launch hero2025_nav_bringup rviz_launch.py   # 另一终端
```

**步骤**:

1. 静置 30 s:RViz 里 `/localization/cloud_registered` 成形、机器人
   位姿抖动在厘米级。
2. 遥控推车慢速走一个已知尺寸的闭环(比如绕场地一圈回到起点)。
3. 对比终点位姿与起点:平移误差目标 < 场地尺寸的 1%(28 m 场地约
   30 cm 量级),yaw 漂移 < 5°。

**判读**:

- 点云"糊/拖影" → 时间戳或外参问题,先查雷达驱动时间源。
- 位姿慢慢斜着漂 → IMU 外参/重力对齐,查 `hero_normalized.yaml` 的
  extrinsic 段。
- 突然跳变到荒谬坐标 → 仿真里见过同款(高负载下 LIO 发散),记录
  当时负载与日志,重启复测。

---

## 2. 阶段二:建图

**目的**:产出可用的先验 PCD,并顺带做定位的加长测试。

**步骤**:

1. 仍在 `mode:=super_lio`(建图态,LIO 拥有 map 帧)。遥控覆盖全场:
   场地四角、中央高地、坡道、资源岛——**死角没扫到,重定位就会在
   那里失败**。
2. 车速从 0.5 m/s 起,确认不漂再逐步提速。
3. 保存:

```bash
ros2 service call /localization/save_map std_srvs/srv/Trigger {}
# PCD 落在 navigation/super_lio/super_lio/map/
```

**判读**:RViz 点云里检查 PCD 完整性——墙线锐利(双层重影说明某些
圈漂了,重跑那段)、覆盖无空洞。存两份不同时段的图对比,一致性是
定位质量的最直接证据。

---

## 3. 阶段三:重定位

**目的**:任意位姿开机,能把 map 帧拉回真实位置。

命令与操作细节见 `docs/deployment/relocalization.md`(small_gicp 需
RViz 2D Pose Estimate 或 init_pose 给初值;全局重定位暂不可用),这里
只列实车判读:

1. `GICP accepted` 后,推车走动,RViz 里机器人位姿与真实位置贴合、
   点云与先验图重合不"错层"。
2. 故意给偏差 2 m / 90° 的错初值,看它收敛还是被
   `max_registration_translation_correction` 跳变限制拒掉——拒掉是
   **正确行为**,说明保护在位。
3. 断电重启到不同位置再测一轮,冷启动成功率要做记录(这决定比赛
   时的开机流程敢不敢用 auto)。

---

## 4. 阶段四:导航闭环

**目的**:整链路上车——dog_map 栅格、规划、MPC 跟踪。

**注意命令形式**:nav2 与雷达驱动是默认关闭的开关(fail-closed),
不带开关的旧命令 `mode:=integrated` **拉不起 nav2**——必须显式
`nav2:=true lidar_driver:=true`(组装具备、未实车验证;手动核验清单
见 §7):

```bash
# 实车全导航 = 整车 + nav2 栈(navigation_launch + map_server + dog_map,
# RMUC 先验图)+ livox 雷达驱动(/sensors/* remap)
ros2 launch hero2025_nav_bringup sentry_bringup.launch.py \
  mode:=integrated nav2:=true lidar_driver:=true
ros2 launch hero2025_nav_bringup rviz_launch.py
```

RViz 用 Nav2 Goal 发点。**从简单到复杂递进**:

1. 近距离直线(2~3 m):能到、能停。
2. 场地对角线:路径绕障合理,巡航速度贴 `max_velocity: 2.2`。
3. 连续多目标(巡回):**这是仿真里翻过车的场景**——重点看第一个
   目标完成后第二个目标能否正常启动(MINCO 热启动修复的对象)。
4. 动态遮挡:人站在路径上,看局部避障与恢复。

**判读速查**(症状 → 先看哪):

- 机器人不动,日志刷 `物理不可行` → MINCO 起始速度异常,抓
  `/localization/odometry` 的 twist 与 smoother 日志对照。
- `exceeded maximum iterations` → 规划器在 unknown 区域迷路:costmap
  没铺开(雷达覆盖不足)或目标不可达;结合第 0 节第 3 条评估重试
  上限。
- 机器人行为与 RViz 显示不符 → 先怀疑定位漂移,别调控制器参数。
  gz 真值不存在了,以场地实物为基准核对。
- `Robot is out of bounds` → LIO 发散,立即停,记录负载与日志。

**实车新增变量**(仿真没有的,遇到问题先想到它们):控制与执行间的
延迟(MPC 假设速度指令即执行,真底盘有响应滞后)、轮子打滑(里程计
说走了 1 m 实际 0.8 m)、电机饱和。表现为系统性超调/画龙时,先降
`max_velocity`/`max_acceleration` 验证,再考虑调 MPC 权重。

---

## 5. 录包与回归纪律

每次测试录:`/localization/odometry`、`/localization/cloud_registered`、
`/rog_map/inf_occ`、`/cmd_vel_chassis`(或 `/control/nav_cmd_vel`)、
`/tf`。问题复现的最低要求是"同一现象录包里能看到"。

调参铁则(与自瞄一致):一次只改一个维度;改前改后各录一份;参数
改动当天记录到本文件末尾的记录段。

---

## 6. 总验收清单

按顺序全绿,导航部分才算完成:

1. **定位**:闭环一圈误差 < 1%;静置无漂移。
2. **建图**:PCD 覆盖完整、无重影;两次建图一致。
3. **重定位**:错初值能收敛或被正确拒掉;冷启动成功率记录在案。
4. **导航**:近/远/连续/遮挡四场景通过;无"物理不可行"风暴;到点
   停得住。
5. **回归**:全链路话题录包留档;每次参数改动有据可查。
6. **手动核验**:§7 四条(逐点时间字段 / /sensors remap / 60 s 录包
   回放 / lifecycle 逐节点)逐条执行并留档——这些无法自动化。

---

## 7. 实车手动核验清单(无法自动化,上车当天人工逐条过)

以下各项在无硬件环境下**无法自动化**,是"组装具备(dry-run + 契约
验证)"与"实车已验证"之间的缺口。逐条给出现场命令与判据;任一条
不过,先停流程定位,再继续。

### 7.1 驱动 PointCloud2 逐点时间字段(D1 风险核验)

super_lio 实车契约路径 `/sensors/lidar`(PointCloud2)按 VELO16 解析
(`lidar_type: 3`),读 velodyne 的 `time`(float32)字段;而 livox
驱动的 PointCloud2 原生字段是 `timestamp`(double)。若 `time` 字段
缺失或全零,`ROSWrapper.cpp` 的 `end_time==start_time` 守卫会**静默
吞掉逐点去畸变**(症状:点云拖影/糊)。风险记录见
`navigation/super_lio/super_lio/config/hero_normalized.yaml` D1 注释。

```bash
# a) 确认字段表里存在 time(类型 float32):
ros2 topic echo /sensors/lidar --field fields --once

# b) 实测一帧首末点时间跨度(判据:> 0,10 Hz 一帧约 0.1 s):
python3 - <<'PY'
import rclpy, struct
from sensor_msgs.msg import PointCloud2
rclpy.init()
node = rclpy.create_node('time_span_check')
def cb(m):
    names = [x.name for x in m.fields]
    f = next((x for x in m.fields if x.name == 'time'), None)
    if f is None:
        print(f"NO 'time' field (fields={names}) -> D1 risk CONFIRMED")
    else:
        fmt = 'f' if f.datatype == 7 else 'd'
        t0 = struct.unpack_from(fmt, bytes(m.data), f.offset)[0]
        t1 = struct.unpack_from(fmt, bytes(m.data),
                                (m.width - 1) * m.point_step + f.offset)[0]
        print(f"points={m.width} end-start={t1 - t0:.6f}s")
    raise SystemExit(0)
node.create_subscription(PointCloud2, '/sensors/lidar', cb, 10)
rclpy.spin(node)
PY
```

判据:字段表含 `time` 且 end−start ≈ 0.1 s > 0。若只有 `timestamp`
没有 `time`,或跨度为 0 → D1 风险命中,**停止后续阶段**,先解决逐点
时间字段(改解析或换字段),不要带着拖影点云跑定位。

### 7.2 `/sensors/*` remap 实测(1 pub 1 sub 契约)

```bash
ros2 topic info /sensors/lidar   # 期待:1 个发布者(lidar_driver)
                                 #       1 个订阅者(super_lio)
ros2 topic info /sensors/imu     # 同上
```

判据:两端计数都恰好为 1。0 pub = 驱动未起或 `xfer_format` 不对
(需双输出 CustomMsg + PointCloud2);出现第 2 个订阅者 = 有节点绕过
`/sensors/*` 契约,查 `ros2 node info` 定位。

### 7.3 录 60 s RMUC bag 供回放验收(仓库无 bag,需现场录)

回放验收脚本 `scripts/verification/verify_replay.sh` 需要真实录包,
仓库内没有现成 bag,agent 无法录制——**必须现场录**:

```bash
ros2 bag record -d 60 -o rmuc_field_60s \
  /sensors/lidar /sensors/imu \
  /localization/odometry /localization/cloud_registered \
  /rog_map/inf_occ /control/nav_cmd_vel /tf

# 回实验室跑回放验收(默认分析 odometry/cloud_registered/nav_cmd_vel):
bash scripts/verification/verify_replay.sh rmuc_field_60s
```

判据:`verify_replay.sh` exit 0,文本 + JSON 报告落盘留档。

### 7.4 `nav2:=true` 首次拉起后 lifecycle 逐节点确认

```bash
for n in map_server controller_server planner_server smoother_server \
         behavior_server bt_navigator waypoint_follower velocity_smoother; do
  printf '%s: ' "$n"; ros2 lifecycle get_state "/$n"
done
```

判据:全部节点 `active [3]`(`map_server` 仅 `nav2:=true` 时存在;
`dog_map_node` 非 lifecycle 节点,用 `ros2 node info /dog_map_node`
确认其订阅 `/localization/cloud_registered` 即可)。停在
unconfigured/inactive 的,查 `lifecycle_manager_navigation` 日志。

---

## 8. 参数调校记录(测试时追加)

> 格式:日期 / 场景 / 改了什么 / 观察到什么 / 结论。
> (空,待实车填写)
