# 导航运行可视化（bag → HTML 报告）

## 为什么要有它

`scripts/verification/` 里的回放分析和验收门禁给出数字和通过/不通过，但看不出"机器人走了哪条路、在哪里丢了定位、重定位把位姿拉了多远"。这套工具是它们上面的可视化层：跑一次导航时录一个 bag，一条命令生成一个**单文件 HTML 报告**，浏览器直接打开，不需要联网、不需要装任何库（只用 Python 标准库，图是内联 SVG）。

- 仿真和实车用同一套流程，报告可以归档、可以互相对比（同时输出 `*.summary.json`，方便做回归比较）。
- 它不改变现有的 `analyze_nav_bag.py` / `check_nav_acceptance.py` / `verify_replay.sh` 的行为；打开 bag 复用 `scripts/verification/nav_bag_reader.open_reader`（mcap 或 sqlite3）。

## 三步用法

```bash
# 1. 录制（导航栈已起来之后；Ctrl-C 结束，或用 -d 指定秒数）
scripts/nav_record.sh -d 300 -o bags

# 2. 生成报告（上一步结束时会打印这条命令，原样复制即可）
python3 scripts/nav_report.py bags/nav_run_20261024_153000 \
  -o reports/nav/run1.html \
  --map navigation/hero2025_nav_bringup/maps/rmul_2027.yaml

# 3. 用浏览器打开
xdg-open reports/nav/run1.html
```

`nav_record.sh` 参数：`-d SECONDS`（到时自动停）、`-o OUTDIR`（默认 `bags/`，bag 目录名 `nav_run_<时间>`）、`--no-rosout`、`--extra "topic1 topic2"`、`--ground-truth [ENTITY]`（仅仿真，见下面“仿真真值叠加”）、`--gt-world NAME`。有 mcap 插件就存 mcap，否则存 sqlite3。固定录制这些话题（不存在的话题不会报错）：

`/tf /tf_static /localization/odometry /localization/state /localization/pose_trusted /localization/reloc_status /goal_pose /initialpose /plan /local_plan /cmd_vel_chassis /control/nav_cmd_vel /cmd_vel_controller /navigate_to_pose/_action/status /navigate_to_pose/_action/feedback /rosout`

注意 `_action/*` 是隐藏话题，脚本已加 `--include-hidden-topics`。

`nav_report.py` 参数：

| 参数 | 含义 |
|---|---|
| `BAG_DIR` | bag 目录；不存在或打不开 → 退出码 2 并给出一行说明 |
| `-o report.html` | 输出文件，默认 `reports/nav/<bag名>.html`（已在 `.gitignore`）。同时写 `report.summary.json` |
| `--map x.yaml` | nav2 地图（pgm + yaml）画在轨迹背景；缺失/损坏只警告，不失败 |
| `--prior-pcd file.pcd` | 先验点云（ascii / binary / binary_compressed）的俯视密度图作背景 |
| `--json-out run.json` | 把抽取出的数据另存为 JSON |
| `--from-json run.json` | 完全不碰 ROS：重新渲染，或渲染仿真器直接产出的数据 |
| `--title T` | 报告标题 |
| `--max-plot-points N` | 每条曲线最多画多少点，默认 4000；30 分钟的 bag 约 1.5 MB |
| `--gt-align-window S` | 仅当 bag 里有仿真真值：用定位正常的前 S 秒（默认 8）估计 Gazebo world → map 的刚体变换 |
| `--gt-origin X Y YAW` | 仅仿真真值：直接给出 world→map（map 坐标系原点在 Gazebo world 里的位姿，米/米/弧度），跳过自动对齐 |
| `--gt-entity NAME` | 真值话题里机器人的 Gazebo 实体名，默认 `sentry_robot` |
| `--no-gt` | 忽略 bag（或 `--from-json` 数据）里的真值，报告和没录真值时一样 |

## 各个面板是什么

页面从上到下一页滚动，顺序固定：

1. **摘要**：行驶距离（用 odom 坐标系累计，不会被重定位跳变虚增）、平均/最大速度、目标总数/成功/中止/取消、`pose_trusted` 时间占比、定位状态转移次数、接受的全局重定位次数、最大的 map→odom 跳变（卡片下方和悬停提示里写着发生的时间）。缺数据的格子显示"—"并注明缺什么。
2. **轨迹**（map 系俯视，等比例，单位米）：背景是占据栅格或先验点云密度；路径按速度着色（单色蓝色 5 级，图例色条左端是慢、右端是快；浅色主题越深越快，深色主题越亮越快）；起点（空心圆）、终点（实心方块）；编号圆点是目标，圆点颜色和右上角小图标表示结果（✓ 成功 / ✕ 中止 / － 取消 / … 未结束）；目标之后的第一条 `/plan` 画成灰色细线；定位事件用"图标 + 文字"标出：SUSPECT、LOST、全局重定位接受（位置取日志里的 `pose=(x, y)`）、LIO 重启。鼠标悬停路径显示该点的时间/位置/速度/状态，悬停标记显示详情；滚轮缩放、拖动平移、双击或"Fit"复位。悬停时下方时间线的十字线会联动。
3. **时间线**（共用一条时间轴，十字线联动所有面板，不用双轴，每个量一个小图）：
   - 速度：实际 vs 指令（同一单位，两条线，图例 + 直接标注）。指令取 `/cmd_vel_chassis`、`/control/nav_cmd_vel`、`/cmd_vel_controller` 中第一个有数据的，Twist 和 TwistStamped 都支持。
   - 偏航角速度：指令（有里程计时同时画实际）。
   - 定位状态带：NORMAL / OBS_DEGRADED / SUSPECT / LOST / INITIALIZING，下面一条 `pose_trusted` 带。每段都是"颜色 + 图标 + 文字"，不只靠颜色。
   - map→odom 修正：相对第一个值的 |Δxy|（offset）和相邻样本之间的步长（step），重定位跳变在 step 上是尖峰。
   - 配准 mean_error（对数坐标）：来自 `/rosout` 的 `GICP accepted/rejected ... mean_error=`，接受是圆点，拒绝是叉。
   - 目标与结果：每个目标一段（SUCCEEDED / ABORTED / CANCELED / UNFINISHED，图标 + 文字），悬停可看目标位置的来源。
   - 到当前目标的距离：每个目标一段。优先用 nav2 的 `feedback.distance_remaining`（`/navigate_to_pose/_action/feedback`，每个目标内部按 0.1 s 抽样，目标刚开始、路径还没算出来时 nav2 发的 0.0 会被丢掉）；没有 feedback 的目标，退回到 map 系位姿到目标位置的直线距离。两种来源同时出现时图例分别标注 `nav2 feedback` 和 `straight-line`。
   **目标位置从哪来**：实际跑导航时目标通常是通过 `navigate_to_pose` action 发的，bag 里没有 `/goal_pose`。所以目标位置按下面的顺序取：
   1. 有 `/goal_pose`（且时间上和 action 目标对得上）就用它；
   2. 否则用 **planned goal**：该 action 目标被接受之后收到的第一条 `/plan` 的最后一个位姿；
   3. 两者都没有，目标计数照常，但没有位置，轨迹上没有标记，距离面板退回 feedback（如果有）。

   轨迹面板的说明行会写“N from /goal_pose, M planned goals”，悬停标记时有“position source”一行，事件表里的目标行结尾是 `[goal_pose]` 或 `[planned goal]`。planned goal 是规划器的终点，会被 costmap 或容差调整，和你点的位置可能差几厘米到几十厘米。位置重合的标记（比如连续两个目标到同一点、或 LOST 标记压在起点上）会按屏幕像素错开显示，悬停提示里有“drawn offset”一行，坐标仍是真实值。
4. **事件表**：时间、类型（图标 + 文字）、内容。包含定位状态转移（`/rosout` 的 `Localization state A -> B: reason` 和 `/localization/state` 话题）、全局重定位接受、目标发送与结果、LIO 重启/种子、`/initialpose`。bag 里的所有文本都会做 HTML 转义。
5. **页脚**：生成时间、工具版本、哪些话题有数据/缺失、被丢弃的非有限值和时间倒退的样本数、备注（比如"map→odom 缺失，按恒等处理"）。

每个图下面都有"Table view"，展开就是同一份（抽稀后的）数据表，键盘和读屏可用。右上角按钮可在自动/浅色/深色之间切换，默认跟随系统。

## 怎么读轨迹和状态带

- 路径颜色看色条：同一条路径上颜色突变的位置就是加减速的位置。
- 轨迹上出现一个 SUSPECT/LOST 标记，对照下面的状态带：橙色/红色段对应的时间就是丢定位的时间；LOST 之后紧跟的"RELOC ACCEPTED"标记是重定位把位姿接回来的位置。如果路径在这里出现一条直线跳跃，那是 map→odom 被修正（map→odom 面板的 step 尖峰就是它）。
- `pose_trusted` 带出现红色"NOT TRUSTED"：这段时间导航不应该相信 map 系位姿；如果这时速度指令仍然不为零，值得检查。
- 配准面板里 accepted 的 mean_error 稳态值可以直接用来标定 `global_reloc.max_accept_mean_error`（见 `relocalization.md`）；一串红叉说明配准持续被拒。
- 距离到目标曲线末端没有降到容差附近、目标又被 ABORTED：看那段时间的状态带和 `/plan`。

## 仿真真值叠加（可选，仅仿真）

### 为什么

仿真里定位曾经锁定到场地的点对称位姿（偏了 6.4 m），而 `pose_trusted` 一直是 true。报告只画节点自己的估计，这个误差完全看不出来。仿真器知道机器人的真实位姿，把它一起录下来，报告就能直接画出“估计错了多少、错的时候节点还信不信自己”。**实车没有真值，不要用。**

### 怎么录

```bash
# 仿真已经起来之后（默认世界名 default，实体名 sentry_robot）
scripts/nav_record.sh -d 120 -o bags --ground-truth
# 实体名或世界名不同：
scripts/nav_record.sh --ground-truth my_robot --gt-world default
# 生成报告：不需要额外参数，真值自动识别；实体名不是默认值时脚本结束时打印的命令里已带 --gt-entity
python3 scripts/nav_report.py bags/nav_run_<时间> -o reports/nav/sim.html
```

`--ground-truth` 在录制期间额外起一个桥，录制结束（正常结束、`-d` 到时、Ctrl-C、`ros2 bag record` 失败；收到 TERM/HUP 时在录制进程退出后）时用 trap 停掉，不会遗留进程：


```
ros2 run ros_gz_bridge parameter_bridge \
  /world/<world>/dynamic_pose/info@tf2_msgs/msg/TFMessage[gz.msgs.Pose_V \
  --ros-args -r /world/<world>/dynamic_pose/info:=/sim/ground_truth -r __node:=nav_record_gt_bridge
```

桥放在单独的会话里（`setsid`），终端的 Ctrl-C 不会直接打到它，由脚本的 trap 负责停；录制的话题是 `/sim/ground_truth`（`TFMessage`），和标准话题一起进同一个 bag。桥一启动就退出（比如没装 `ros_gz_bridge`）时脚本直接报错退出，不会静默录一个没有真值的 bag。只有 `kill -9` 脚本才会留下桥，此时 `pkill -f nav_record_gt_bridge`。

**世界名和 SceneBroadcaster**：`dynamic_pose/info` 由世界里的 `SceneBroadcaster` 插件发布。仓库里只有 `rmul_2027.sdf`（世界名 `default`）和 pb_rm_simulation 的几个 `RMUL/RMUC 2024/2026` 世界加载了它；`rmuc_2027.sdf`（世界名 `rmuc_2027`）和 `empty_livox.sdf` 没有加载，那里不会有这个话题，报告会注明“话题在 bag 里但没有消息”。

### 实体怎么认

桥把 Gazebo 的 `Pose_V` 转成 `TFMessage`。本机装的 `ros_gz_bridge`（Jazzy 1.0.22）**不保留实体名**：用 `gz topic -p` 往 `/world/default/dynamic_pose/info` 发 `Pose_V`（每个 `pose` 带 `name`），桥接出来的每个 transform 的 `child_frame_id` 和 `header.frame_id` 都是空串（本机在隔离的 ROS 域和 Gazebo 分区里实测过，没有起仿真器）。所以提取器这样挑：

1. 有任何非空的 `child_frame_id`：取以实体名结尾的那一个（`sentry_robot`、`default/sentry_robot`、`default::sentry_robot` 都算，`my_sentry_robot`、`sentry_robot/base_link` 不算；同时有精确匹配和后缀匹配时取精确的；消息里有别的实体不影响）。没有匹配就不画，并在备注里列出看到的名字。
2. 全是空串（上面那种情况）：把消息里前 12 个 transform 各当成候选，用下面“对齐方法”里的残差挑**最像节点自己走过的路径**的那个；残差相差不到 2 cm 时取下标小的（模型排在它的 link 前面）。静止的箱子、别的动态物体残差大，不会被选中。选了哪个、各候选的残差写在备注和页脚里。

### 报告里多了什么

- **轨迹**：第二条路径，橙色**虚线**，图例 “ground truth (sim)”，终点是橙色菱形 “truth end”（悬停可看终点处估计的误差）。估计仍是按速度着色的蓝色实线。悬停轨迹时，真值同一时刻的位置有一个橙色圆点，提示框里多一行 “error vs truth”。
- **Position error vs ground truth**（时间线，单位 m，单轴）：|估计 − 真值|。虚线是 0.3 m 和 0.5 m 参考线（0.5 m 是下面“错了”的阈值）。**红色底纹 + “TRUSTED BUT WRONG” 图标和文字**标出 `pose_trusted=true` 而误差 > 0.5 m 的时段。图下面一条 `pose_trusted` 带（TRUSTED / NOT TRUSTED，图标 + 文字）。悬停十字线和别的图联动。
- **Yaw error vs ground truth**（时间线，单位 deg，单独一张小图，不和位置误差共用坐标轴）：朝向差的绝对值，0–180°。
- **摘要卡片**：`Max position error`、`Final position error`、`% of trusted time with error > 0.5 m`（“信任了但是错”的占比，只算 `pose_trusted=true` 的时间，按时间加权；大于 0 时带红色图标和 TRUSTED BUT WRONG 字样）、`Truth alignment residual`。
- **事件表**：误差第一次在 `pose_trusted=true` 时超过 1 m，加一行 `TRUSTED BUT WRONG`（图标 + 文字，位置取当时的估计位置，轨迹上也有对应标记）。
- 每个图都有表格视图；页脚有 “Simulator ground truth” 小节（话题、实体、匹配方式、对齐结果）。
- `*.summary.json` 新增：`max_position_error_m`、`final_position_error_m`、`trusted_wrong_percent`、`gt_alignment_residual_m`（没有真值或被拒绝时为 `null`；被拒绝时 `gt_alignment_residual_m` 仍给出算到的残差），以及 `gt_status`（`none` / `ok` / `refused`）。`--json-out` / `--from-json` 带着真值序列、实体信息和对齐结果，重新渲染不需要 bag。
- bag 里没有真值话题时，报告和以前完全一样（页面除了内联的 CSS/JS，内容逐字节相同）。

### 对齐方法和失败时的行为

真值是 **Gazebo world 系**下的位姿，节点的估计在 **map 系**，两者差一个未知的刚体变换（旋转 + 平移）。对齐的做法：

1. 取从“第一个可用样本”起的 `--gt-align-window` 秒（默认 8）里，定位状态不是 `SUSPECT` / `LOST` / `INITIALIZING` 的路径样本（没有状态数据时全部可用），真值按时间线性插值到这些样本上（插值跨度超过 0.5 s 的丢掉）。
2. 窗口里机器人走过的范围 ≥ 1.5 m：用位置点集做 2D Umeyama（最小二乘）求旋转和平移；范围更小（基本没动）：旋转取各样本偏航差的圆周平均，平移再对齐质心。拟合后去掉残差大于 3 倍中位数（至少 0.1 m）的离群点再拟合一次，**残差始终按窗口里全部样本算**（RMS）。
3. 结果存成 map 坐标系原点在 world 里的位姿（tf 的 world→map），再把整条真值序列变换到 map 系。残差（RMS 和最大值）写在页脚、备注和 `summary.json`。

**拒绝画真值**（不画虚线、不画误差图、误差类卡片显示 “—”、不触发事件，备注和页脚写明原因，误差面板是一张写着原因的空面板）的条件：

- 窗口里配对样本少于 20 个或覆盖不足 1 s（真值话题没有消息、路径没有、都在 LOST 等）；
- 残差 RMS 大于 0.3 m：窗口里真值和节点不是同一个刚体变换（实体选错、节点本来就不对、两边时钟不同步）。

这时可以用 `--gt-origin X Y YAW` 手工给出 world→map：它是 **map 坐标系原点在 Gazebo world 里的位姿**（tf 的 world→map，单位 m、m、rad）。典型用法是 map 系就是出生点（自建图模式，map = 出发时的 LIO odom 系）：直接传机器人出生位姿（`ros_gz_sim create` 的 `-x -y -Y`）。手工给定时不会因为残差大而拒绝，但残差 > 0.3 m 会在备注里警告“起点处节点和原点已经对不上”。**节点一开始就错的时候（例如启动即锁到对称位姿），自动对齐会把这个错误当成对的吸收掉，必须用 `--gt-origin`。**

### 假设和限制

- **自动对齐假设窗口里节点的位姿是对的。** 如果节点在前几秒就已经偏了，自动对齐会把这个偏移吸收，之后的误差只显示相对偏移的变化。这是设计上的取舍，报告页脚和备注都写了这个前提，要看绝对误差请用 `--gt-origin`。
- 只用平面 x、y、yaw，不看高度。真值取模型位姿，本仓库的 `sentry_robot` 的 `base_link` 在模型原点正上方 0.1 m，所以和节点的 base_link 的 x、y、yaw 一致；换了模型的 base_link 偏移要自己确认。
- 真值和 bag 里别的话题用同一个“接收时间”，桥和 `/tf` 的延迟差（几十毫秒）在 1 m/s 下是厘米级，对 0.3 m 以上的判断没有影响，对 0.05 m 以下的精度不要当真。
- 真值序列按 ≥ 20 ms 间隔抽稀（`dynamic_pose/info` 通常 60 Hz）。
- `% of trusted time` 只算 `pose_trusted=true` 的时间；没有 `/localization/pose_trusted` 话题或始终不被信任时显示 “—”。
- 仅仿真。实车没有这个话题，不要传 `--ground-truth`。

### 实仿验证清单（待在真实仿真里确认）

以下几项本机无法在不起仿真器的情况下确认，写代码时是按文档里的消息约定假设的，第一次在仿真里录的时候逐条核对，有出入请反馈：

1. `ros2 topic list | grep ground_truth`：录制时能看到 `/sim/ground_truth`；`ros2 topic hz /sim/ground_truth` 约 60 Hz（`SceneBroadcaster` 默认）。没有的话先查世界是否加载了 `SceneBroadcaster`、`--gt-world` 是否对（`rmul_2027` 对应世界名 `default`，`rmuc_2027` 没有这个插件）。
2. `ros2 topic echo --once /sim/ground_truth`：`transforms` 里有几个 transform、第一个是不是 `sentry_robot` 的模型位姿（`base_link` 在模型原点上方 0.10 m，所以模型位姿的 `z` 比它的 link 位姿低 0.10 m）；`child_frame_id` 是不是空串（预期是空，若桥版本带了名字，提取器按名字挑）。
3. 报告页脚 “Simulator ground truth”：匹配方式（`child_frame_id` 或 first/候选），备注里 “transform #k” 的 k 是否是机器人；残差应在几厘米到 0.1 m 量级。残差大先怀疑选错实体（看各候选的残差）或时钟。
4. 轨迹上橙色虚线在前 8 s 应该和蓝色实线重合；整个正常跑完时位置误差应小于 0.3 m（参考线以下）。
5. 世界里有动态障碍物（`RMUL2024_world_dynamic_obstacles` 等）时，`dynamic_pose/info` 里 transform 变多，核对挑中的下标是不是机器人。
6. 手工核对一次对齐：`--gt-origin` 传出生位姿（map = 出生点的自建图模式），残差应当也很小。
7. 终端按 Ctrl-C 和 `-d` 到时各录一次：`pgrep -af nav_record_gt_bridge` 应当没有输出。
8. 复现“锁定到对称位姿但 `pose_trusted=true`”的场景：应当看到 `TRUSTED BUT WRONG` 事件、位置误差图上的红色底纹、`trusted_wrong_percent` 大于 0。

## 示例

仿真（先按 `STARTUP.md` 起仿真，起来后再录）：

```bash
scripts/nav_record.sh -d 120 -o bags
python3 scripts/nav_report.py bags/nav_run_<时间> -o reports/nav/sim.html \
  --map navigation/hero2025_nav_bringup/maps/rmul_2027.yaml
```

实车（有先验点云就加 `--prior-pcd`，自建图模式没有 PCD 就不加；`<先验点云>.pcd` 换成场地实际使用的文件）：

```bash
scripts/nav_record.sh -o /media/usb/bags --extra "/diagnostics"
python3 scripts/nav_report.py /media/usb/bags/nav_run_<时间> -o reports/nav/field.html \
  --map navigation/hero2025_nav_bringup/maps/RMUC.yaml \
  --prior-pcd <先验点云>.pcd
```

不接 ROS 的场景（仿真器自己写数据，或重新渲染）：

```bash
python3 scripts/nav_report.py --from-json run.json -o reports/nav/replot.html --title "第 3 次"
```

`run.json` 的格式就是 `RunData.to_dict()`（见 `scripts/nav_viz/model.py`），时间都是 bag 秒。

## 限制

- 数据源全部可选，缺的面板会写明"需要哪个话题"；只有 `/tf` 时也能出报告（速度由位姿差分得到，没有指令和定位状态）。
- map→base 是按最近时间把 `map→odom` 和 `odom→base_link` 相乘，只用平面位置和偏航；`map→odom` 缺失按恒等处理并在页脚注明。
- 路径样本最多 50 Hz；曲线按"每个时间桶取最大/最小"抽稀，尖峰会保留，但点数不等于原始样本数。摘要里的数值用完整数据计算。
- 目标和 action 结果靠时间配对（最近一条先于该 action 出现的 `/goal_pose`）；只有 action、没有 `/goal_pose` 的目标位置取 planned goal（见上），没有 `/plan` 时才没有位置。
- feedback 里的 `current_pose` 目前没有用，`distance_remaining` 是 nav2 沿路径算的剩余距离，会比直线距离长。
- 报告里的时间是 bag 的接收时间，不是 header 时间；非有限值和时间倒退的样本会被丢弃并计数。
- PCD 的先验图只做俯视密度，不做高度过滤；`binary_compressed` 的超大文件会比较慢（点数超过 200 万会按步长抽样）。
- 占据栅格忽略 yaml 的 origin 偏航；超过 1400 像素的地图会降采样（占据优先，薄墙不会消失）。
- 仿真真值叠加的前提、限制和失败行为见上面“仿真真值叠加”一节；它只用平面位姿，自动对齐假设窗口里节点是对的。
- 这是看图工具，不是验收门禁：通过/不通过仍以 `check_nav_acceptance.py` 为准。图的可访问性（颜色校验、表格视图、键盘焦点）做了，但完整的 WCAG 评估需要人工用辅助技术测试。
