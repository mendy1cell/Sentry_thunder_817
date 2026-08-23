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

**代码侧三个已知未爆弹**(仿真里踩过、实车配置还留着,上车前 5 分钟
修掉):

1. 实车 `nav2_params.yaml` 的 `plugin_lib_names` 仍列着 48 个 nav2
   自带 BT 插件——当前 nav2(1.3.12)启动时自动注册它们,参数再列一遍
   会双重注册,bt_navigator 直接起不来。对齐 sim 版:只留
   `pb_is_stuck_condition_bt_node`。
2. 同文件 `default_server_timfeout: 100` 是拼写错误(应为
   `default_server_timeout`,单位 ms;100 ms 在实车负载下必超时)。
   对齐 sim 版的 1000。
3. 行为树外层 `number_of_retries="150"`:规划失败会空转重试近 4 分钟
   且 controller 攥着旧轨迹继续跑——实车上是真车乱跑。建议 3~6,
   可等实车数据后再定,但要带着这个认知上车。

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
RViz 2D Pose Estimate 给初值;shinji 零初值;auto 梯度升级),这里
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

```bash
ros2 launch hero2025_nav_bringup sentry_bringup.launch.py mode:=integrated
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

---

## 7. 参数调校记录(测试时追加)

> 格式:日期 / 场景 / 改了什么 / 观察到什么 / 结论。
> (空,待实车填写)
