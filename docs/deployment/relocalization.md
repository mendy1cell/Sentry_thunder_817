# Cold-start relocalization operation

## Choosing the path at boot

`relocalization` supports only `none` and `small_gicp`.

```bash
ros2 launch hero2025_nav_bringup modes_launch.py \
  mode:=hardware_smoke relocalization:=small_gicp \
  prior_map:=/data/maps/prior.pcd
```

`prior_map` is a single `.pcd` file path. Any other value (including a
directory) fails the launch before any node starts.

Default (`none`) keeps pure odometry with the backend in `odom` frame and a
bringup-level identity `map -> odom` publisher (canonical chain
`map -> odom -> base_link`); map origin = boot pose.

## Small_gicp path

1. Boot with `init_pose` at the approximate field position (spawn-point
   prior), or publish `PoseWithCovarianceStamped` to `/initialpose` (RViz 2D
   Pose Estimate).
2. Watch the node log and `/localization/state` (`<STATE>: <reason>`):
   `INITIALIZING` publishes no `map -> odom`; after the first accepted
   alignment the state is `NORMAL` and `/localization/pose_trusted` is
   `true`. Every state transition is logged at INFO with its reason.
3. Correction jump limits (`max_registration_translation_correction`,
   `max_registration_yaw_correction`) prevent runaway updates; tracking
   observations also pass a statistical gate (see the package README).
4. `SUSPECT` holds the last trusted `map -> odom` while recoveries run;
   `LOST` (LIO restart, divergence, failed recoveries) freezes `map -> base`
   at the last trusted pose and `/localization/pose_trusted` turns `false`.
   After a LIO restart the node seeds itself from the last trusted
   `map -> base`; if that fails, re-publish `/initialpose`.

## Global relocalization (temporarily unavailable)

The former zero-initial-guess global localizer and the `auto` escalation
mode have been removed. Until their replacement lands there is no automatic
global relocalization: the initial pose must come from `init_pose` / the
spawn-point prior or from RViz `/initialpose`, and a lost lock is recovered
by re-publishing `/initialpose`. A Scan Context based global relocalization
is planned.

## 对称场地（RMUL 点对称）：LOST 的搜索顺序和“宁可拒绝”

有 `map_bundle`（或自建地图）时，`LOST` 状态每 `retry_period_s`（2 s）自动搜索一次。场地是点对称的，一个位置和它的对称点从 `mean_error` 上几乎分不出来，所以顺序和策略是：

1. **先以最后可信的 `map->base` 为中心做限制搜索**（`global_reloc.lost_radius`，默认 8 m，不限制朝向）。精配准后的位姿必须落在这个半径内才算数。状态文本 `[global: searching (lost restricted (r=8.0 m))]`，结束后是 `[global: lost restricted (r=8.0 m): ...]`。机器人被搬动的距离比“对称点到最后可信位姿的距离”小得多时，对称点在半径外，搜索不会有歧义，会选对。
2. **限制搜索结束但没有位姿，且不是歧义**，等 `LOST` 持续满 `global_reloc.lost_unrestricted_after_s`（默认 5 s）再做全图搜索（`[global: lost unrestricted: ...]`）。从来没有可信位姿时没有可限制的东西，直接做全图搜索。
3. **歧义不升级**：限制搜索如果报 `ambiguous`（真值和对称点都在半径里，且 `mean_error` 相差不到 `global_reloc.ambiguity_ratio`，默认 1.5），不会再去做全图搜索（那只会更歧义），按 `retry_period_s` 重试限制搜索。
4. `~/relocalize` 永远是显式的全图搜索，不受上面的顺序和延迟影响。

实测教训（RMUL 仿真，真实 LIO 扫描，先验地图包）：机器人被搬动约 5.2 m，最后可信 `(3.8, 0.6)`，真值 `(0.0, -3.0)`，点对称的对称点约 `(-0.4, -1.6)` 偏航差 180°，离最后可信位姿 4.8 m，比真值更近。真值的 `mean_error` 约 0.24，对称点 0.1798，比值 1.33，旧默认 1.1 挡不住，全图搜索接受了对称点，`pose_trusted` 保持 true，位置错了 6.4 m。现在比值默认 1.5，同样的情形会被判歧义并拒绝。注意：这种情形下真值（5.2 m）比对称点（4.8 m）还远，靠“离最后位姿近”也选不出真值，所以结果是**拒绝**而不是选对，这是有意的策略：场地分不出位置时，宁可停在 `LOST`、`pose_trusted=false`，也不静默选一个。

`SUSPECT` 的局部搜索半径是 `global_reloc.suspect_radius`（5 m）。搜索以 `no candidate verified` 结束时日志会写 `SUSPECT local search: no candidate verified within 5.0 m of the last trusted pose`：看到它说明机器人可能被搬得比半径远。`state_machine.suspect_failures_before_lost` 从 3 提到 6，给局部搜索更多机会（约 3 s）；失败够数后进 `LOST`，由上面的 `lost_radius` 搜索接手。

**节点一直停在 `LOST` 时操作员怎么办**（状态文本里是 `ambiguous` 或 `no candidate`）：

- 在 RViz 里用 `2D Pose Estimate` 发 `/initialpose`，给机器人真实位置和朝向。先停车，等第一次接受后再走。这是现在唯一可靠的办法。
- 或者用 `ros2 service call /small_gicp_relocalization/relocalize std_srvs/srv/Trigger`，只在场地不对称的位置才可能成功；对称场地里同样会报歧义。
- 以后：UWB 的 `gate` 模式接入后，可以用 UWB 位置在两个对称点里选一个（还没实现，见 `docs/CHANGELOG.md` 待办）。

参数都在 `config/hero_normalized.yaml` 的 `global_reloc.*` 和 `state_machine.*` 里，说明见包 README。

## 没有先验地图：自建地图（`self_map:=true`）

比赛完全没有先验地图（现场建图也来不及）时：

```bash
ros2 launch hero2025_nav_bringup modes_launch.py \
  mode:=hardware_smoke relocalization:=small_gicp self_map:=true
# 仿真：sim_launch.py mode:=navigation relocalization:=small_gicp self_map:=true
```

- 不传 `prior_map` / `map_bundle`；传了会在启动前报错（`self_map:=true` 与先验地图互斥，节点自己也会拒绝启动）。`self_map:=true` 只能和 `relocalization:=small_gicp` 一起用。默认 `self_map:=false`，原来的 `prior_map` 要求不变。
- map 坐标系就是出发时的 LIO `odom` 系：`map->odom` 初值是 `init_pose`（默认恒等），打开 `spawn_prior.enabled` 时由出生点先验给出。拿到第一个 `odom->base_link` 就进 `NORMAL`，`pose_trusted` 为 `true`，不做 GICP。
- **不做跟踪配准**：地图是同一个 LIO 自己建的，没有漂移信息，所以 `map->odom` 一直是初值，漂移不会被修正。状态只会因 LIO 健康事件（速度异常、发散、重启）离开 `NORMAL`。
- 节点用 `NORMAL` 期间的扫描在线建图（每 2 Hz 一次，状态文本里的 `[self map: kf=N pts=M]` 是关键帧数和点数），后台每 3 s 重建一次配准目标和地图包。LIO 重启后：机器人没动，用内部种子（最后可信的 `map->base`）对当前自建地图配准恢复；机器人被搬动，种子被拒，再用自建地图做全图搜索，接受后 `map->odom` 变成新值，之后的扫描仍进同一张图。
- 自建地图少于 3 个关键帧（`self_map.min_keyframes_for_search`）时不能搜索：状态文本是 `LOST: ... [global: self map too small (N of 3 keyframes installed)]`，`~/relocalize` 返回 `success: false`。开局先让机器人走一小段（几米，至少 3 个关键帧），再指望重启恢复。这时只能靠 `/initialpose` 手动给位姿（只在地图覆盖过的地方才验证得过）。
- 限制：不修正漂移；`NORMAL` 里 LIO 慢漂也会进图（墙变厚）；对称场地（RMUL 点对称）下 `LOST` 的搜索会因歧义被拒（先限制搜索，见上一节），要手动 `/initialpose`；内部重启种子没有歧义检查，只靠严格的 `mean_error` 上限，上限要按场地标定（见包 README 的 “Self map mode”）；地图只含走过的地方。

## 现场建图（适应性训练）

比赛前可能没有机会预先建图。适应性训练时让机器人在场地里跑一圈，用 LIO 的建图模式建出点云，再用一条命令得到先验地图和全局重定位地图包，不需要 CloudCompare。

### 步骤

1. **启动建图模式。** 机器人放在出发点，车头朝向就是之后的 map 朝向。用 LIO 单独起定位链路（或带导航的完整模式），保证 `/localization/save_map` 服务在线：

   ```bash
   ros2 launch hero2025_nav_bringup modes_launch.py mode:=small_point_lio   # 或 mode:=super_lio
   ```

   LIO 的原点就是出发时的 `base_link`，建出来的点云在这个坐标系里。super_lio 需要 `lio.map.save_map: true`（`hero_normalized.yaml` 里已开）。
2. **开一圈。** 低速开遍整个场地，覆盖所有墙面、障碍物和出发区，最后回到出发点附近（回环有助于压住漂移）。不要原地急转，避免 LIO 发散；日志出现 `Robot is out of bounds` 说明 LIO 发散了，重启后重来。
3. **保存并处理，一条命令：**

   ```bash
   ros2 run small_gicp_relocalization onsite_map --output /data/maps/field_$(date +%H%M) \
     --start-pose X Y YAW_RAD
   ```

   - `--start-pose` 是建图出发点在目标 map 坐标系里的位姿（米、弧度），例如出发点就是红方出生点时填它在场地坐标里的 `x y yaw`。这样 PCD、导航栅格图、出生点先验和决策路点共用一个坐标系。不填则保持 LIO 的出发坐标系（出发点为原点，朝向为 x 轴）。
   - 命令依次做：调用 `/localization/save_map`，等原始 PCD 比调用时间新且不再增长，然后跑 `prepare_map`（地面拟合、调平、去离群点、z 裁剪、对齐到 `--start-pose`、生成地图包）。结束时打印总耗时。
   - 原始文件位置：small_point_lio 是 `${SENTRY27_LIO_OUTPUT_DIR:-~/.ros/small_point_lio}/pcd/scan.pcd`（默认）；super_lio 写在源码树 `navigation/super_lio/super_lio/map/map.pcd`，用 `--raw` 指定。已经保存过的文件用 `--no-save --raw FILE`。
   - 输出目录必须是新的或空的，否则拒绝（`--overwrite` 允许覆盖）。
4. **按打印出的参数重启导航：**

   ```bash
   ros2 launch hero2025_nav_bringup modes_launch.py mode:=... \
     relocalization:=small_gicp prior_map:=/data/maps/field_1432/prior.pcd map_bundle:=/data/maps/field_1432/bundle
   ```

   `prepare_map` 之后 `base_link` 在 map 里的 z 仍是 0（LIO 原点，调平绕原点进行），节点参数 `map_ground_z` 保持默认 0 即可。导航栅格图要与这份 PCD 同一坐标系：栅格图的原点和出发点位姿也按 `--start-pose` 对齐。

### 预期耗时

- 开一圈：约 1 到 2 分钟（取决于场地和车速）。
- `onsite_map`：保存约几秒；`prepare_map` 对 66 万点的合成场地（4° 倾斜）在 16 核开发机上约 0.3 s，RMUL 的 6.6 万点地图约 0.1 s。机载电脑按 5 到 10 倍估计，仍在几秒内。典型地图包有 1000 多个关键帧，生成时间在秒级。
- 整个过程几分钟，大部分时间花在开车和重启导航上。

### 要检查什么（`prepare_report.yaml` 和终端摘要）

- `floor.tilt_corrected_deg`：被校正的倾角。LIO 已做重力对齐，正常应在 1° 以内；超过 `--max-tilt-deg`（默认 10°）会直接拒绝，说明地图有问题。几度的倾角也值得查 LIO 的重力初始化。
- `floor.z` 和 `floor.base_link_height`：地面在 map 里的高度，以及 `base_link` 离地高度（`-floor.z`）。应是几厘米到 `base_link` 的真实离地高度。超过 0.3 m 说明 LIO 原点不是 `base_link`，检查 LIO 的 base 外参，并相应设置 `map_ground_z`。
- `floor.inlier_fraction` 和 `floor.rms`：地面内点比例应在几十个百分点，RMS 在 1 到 2 cm 量级。比例很低说明没扫到地面或地面不平。
- `counts`：`outliers_removed` 和 `cropped` 应只占小部分。大量点被删说明体素或离群点参数不合适，或地图很稀。
- `bundle.keyframes`：少于 50 个时终端会警告，说明没覆盖场地或障碍太密；`bundle.bounds_x/y` 应与场地尺寸相符。
- `transform`：`xyz` 应等于 `--start-pose` 的 x y，`rpy_rad` 的 yaw 应等于 `--start-pose` 的 yaw，roll 和 pitch 是调平量。
- 启动导航后看节点日志：`map_bundle floor at z=..., map_ground_z=...: base_link is .. m above the floor`，以及第一次 `GICP accepted` 的 `mean_error`。`global_reloc.max_accept_mean_error` 要按这张地图重新标定（稳态误差的约 1.4 倍）。

### 限制

- 假设场地有一个占主导的地面平面；有大坡道或平台的场地，地面拟合可能选错面（会报倾角或内点异常）。
- 点云漂移不会被修正，所以要回环；其他机器人等动态物体留在图里，只靠离群点滤波去掉孤立点。
- 全局重定位仍受 RMUL 点对称影响（见上文），新地图包不改变这一点。

## Failure modes

> TODO: `fake_vel_transform` has no reference-yaw jump guard. At the moment
> relocalization first converges, `map -> odom` can jump by a large angle and
> the next command cycle may carry a direction error until the next plan
> update. Keep the robot stationary through the first accepted update (see
> the step above); a rate-limited yaw-jump guard is a future hardening item
> and matches the real-car behavior, which also lacks it.

### Failure-mode checklist

- No prior map / missing file: launch fails closed before node start
  (`self_map:=true` is the explicit no-prior-map mode, see above).
- small_gicp keeps rejecting (e.g. wrong initial pose): the state goes
  `SUSPECT` and then `LOST` (`/localization/pose_trusted` = `false`) with
  `map -> base` frozen; re-publish `/initialpose` to re-seed manually.
- After relocation, keep the robot stationary for the first accepted
  update; verify `map -> odom` stability before arming motion.
