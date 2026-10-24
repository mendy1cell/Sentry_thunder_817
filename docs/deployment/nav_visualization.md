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

`nav_record.sh` 参数：`-d SECONDS`（到时自动停）、`-o OUTDIR`（默认 `bags/`，bag 目录名 `nav_run_<时间>`）、`--no-rosout`、`--extra "topic1 topic2"`。有 mcap 插件就存 mcap，否则存 sqlite3。固定录制这些话题（不存在的话题不会报错）：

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
- 这是看图工具，不是验收门禁：通过/不通过仍以 `check_nav_acceptance.py` 为准。图的可访问性（颜色校验、表格视图、键盘焦点）做了，但完整的 WCAG 评估需要人工用辅助技术测试。
