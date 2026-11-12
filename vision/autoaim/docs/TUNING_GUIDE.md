# 自瞄跟踪调参指引（TUNING_GUIDE）

适用对象：RM 战队视觉组成员。你会跑程序、看日志，但没系统调过卡尔曼参数。
本指引带你拿着一块装甲板手动调 `config/plugins/TrackerManager.json`，不需要懂 EKF 数学。

调参总思路：**每一层只回答一个问题**。进了出不来、出了进不去，是第一层的事；
跟得上但抖、跟不抖但滞后，是第二层的事；装甲切换乱跳、小陀打不中，是第三层的事；
ZUPT/NIS 是保险丝，默认即可，没证据不动。逐层向下，别跳层。

所有参数现值均以 `config/plugins/TrackerManager.json` 为准（下文括号内即当前配置值，
配置文件覆盖源码默认值，改 JSON 即生效）。

---

## 0. 调参前的准备

### 0.1 切到 debug_armor 精简链

真实前相机 + 真串口，去掉后视和决策桥，只保留检测→跟踪前向链，日志干净、变量少：

```bash
bash scripts/use_profile.sh debug_armor
./output/app                          # 未装自启：前台跑；已装自启用 systemctl restart rm-autoaim
```

四套插件列表的适用场景对比见 [STARTUP.md §5](STARTUP.md)；没有 C 板时用
`debug_no_serial`（Mock 合成姿态）也能看跟踪曲线，但甩云台测试必须有真姿态源。

### 0.2 打开 Foxglove 曲线

默认即开：可视化开关集中在 `config/visualize.json`（默认总闸开、常用话题开，
热重载，见 [STARTUP.md §6](STARTUP.md)）。含 ThunderDetector / TrackerManager
的 profile 启动后 Foxglove 服务器自动监听 `0.0.0.0:8765`（懒加载）。Foxglove
Studio 连接 `ws://<车载机IP>:8765` 即可，话题清单见 §0.3。

### 0.3 曲线清单

开一个 Plot 面板，把这些量拉进同一条时间轴（topic/字段均为当前实际发布）：

| 曲线（topic · 字段） | 用来看什么 |
|---|---|
| `/tracker_state` · yaw（装甲朝向角） | 装甲切换时刻、小陀相位 |
| `/tracker_state` · v_yaw（目标自转角速度） | 小陀收敛快慢、静止时是否归零 |
| `/tracker_pos` · xc / yc / za（车心轨迹） | 平直度、毛刺、急停收敛 |
| `/tracker_state` · nis | 滤波一致性（§4） |
| `/det_metrics_front` · latency_ms / det_count | 推理延迟抖动、检出稳定性 |

### 0.4 改参数与生效

改 `config/plugins/TrackerManager.json` 后**不需要重编译**，重启即生效：

```bash
./output/app                          # 未装自启：前台跑（先 Ctrl-C 停旧实例）
sudo systemctl restart rm-autoaim     # 已装自启（STARTUP.md §3）时才可用
# 确认新参数加载（前台看终端，托管看 journal）：
journalctl -u rm-autoaim -n 50 | grep -i tracker   # 仅 systemd 托管时
```

### 0.5 黄金法则

1. **一次只改一组参数**。同时动 Q 和 R，你看不出是哪个在起作用。
2. **改前备份**：`cp config/plugins/TrackerManager.json ~/TrackerManager.json.bak`，
   调崩了能一键回滚。
3. **逐层向下**：先把进出稳定调好（§1），再调滤波（§2），再调切换（§3）。
   下层的症状往往是上层没调好引起的。
4. 每次改完做同一套标准动作（下文各节给），看同样的曲线，对比才有意义。

---

## 1. 第一层：跟踪进出稳定性

这一层管状态机：目标怎么从"发现"进到"跟踪"，丢了之后撑多久才放弃。
参数都在 JSON 的 `tracker` 块。

### 1.1 参数速览

| 参数 | 现值 | 作用 | 调大 | 调小 |
|---|---|---|---|---|
| `tracking_thres` | 5 | 连续命中多少帧才进入 TRACKING | 进入慢、更稳、不易误跟 | 进得快、容易被噪声骗进 |
| `lost_time_thres` | 1.0 | 普通兵种丢失后保持 TEMP_LOST 的秒数 | 遮挡容忍久、恢复快 | 丢得干脆、不易拖旧目标 |
| `lost_time_thres_outpost` | 0.5 | 前哨站专用丢失阈值 | 同上（对前哨） | 同上 |
| `lost_time_thres_balance` | 0.4 | 平衡步兵专用丢失阈值 | 同上（对平衡） | 同上 |
| `max_prediction_duration` | 0.3 | TEMP_LOST 期间纯预测的最长秒数 | 遮挡时弹道延续久 | 短暂遮挡就断预测 |

推荐起点（经验起点，需实测）：`tracking_thres` 3~10 帧；`lost_time_thres`
0.5~1.5 s；`max_prediction_duration` 0.2~0.5 s。

### 1.2 步兵 vs 哨兵差异

- **步兵**：交战距离近、遮挡频繁，`lost_time_thres` 可取大（1.0 上下），
  换取遮挡后无缝续跟。
- **哨兵**：远距离吊打、目标多、切换频繁，丢一个目标要尽快换下一个，
  `lost_time_thres` 取小（0.4~0.6 s），避免抱着旧预测不放。

### 1.3 测试动作脚本

拿一块装甲板（或整车）在相机前做四个动作，每个动作看对应判据：

1. **上目标**：装甲板从画面外移入 → 数日志里从出现到 TRACKING 的帧数。
2. **甩云台**：目标已跟踪，猛甩云台 90 度再甩回来 → 看是否续跟还是重跟。
3. **遮挡**：用手挡住装甲板 0.5 s / 1 s / 2 s 各一次 → 看松手后恢复速度。
4. **松手**：目标移出画面 → 看多久真正进 LOST、发布是否停止。

### 1.4 判据表

| 动作 | 算好 | 不好的样子 | 动哪个参数 |
|---|---|---|---|
| 上目标 | 5~10 帧内进 TRACKING | 噪声一闪就误进 | `tracking_thres` ↑ |
| 上目标 | 不漏掉真目标 | 真目标好几秒进不去 | `tracking_thres` ↓ |
| 遮挡 1 s | 松手即续跟，曲线无跳变 | 直接 LOST 重跟 | `lost_time_thres` ↑ |
| 松手 | ~1 s 内停发 | 移走了还在发旧目标 | `lost_time_thres` ↓ |
| 遮挡中 | 预测轨迹合理延伸 | 预测乱飘打飞 | `max_prediction_duration` ↓ |
| 遮挡 0.3 s 内 | 弹道不中断 | 短遮挡也断 | `max_prediction_duration` ↑ |

注意：`lost_time_thres` 调大是把双刃剑，遮挡恢复变好的同时，"跟错旧目标"的
风险也在变大。判据是**遮挡恢复 + 松手放弃都要合格**，不能只看一头。

---

## 2. 第二层：滤波 Q / R

这一层管滤波器"信谁"：Q 说的是模型自己多不确定（允许状态变多快），
R 说的是观测（检测出来的装甲位姿）多不可信。不需要懂矩阵，记住一句话：

> Q 大 = 更信新观测（跟得快、可能抖）；R 大 = 更信模型预测（稳、可能滞后）。

参数在 JSON 的 `ekf` 块。`filter_type` 现值 `ukf`，UKF 的三个形状参数
`ukf_alpha`(0.001) / `ukf_beta`(2.0) / `ukf_kappa`(0.0) 决定采样点散布，
只影响数值精度，不改变"信模型还是信观测"的权衡，**不要动**（alpha 远小于 1
是高斯先验的标准取法，动错会数值发散）。

### 2.1 参数速览

| 参数 | 现值 | 管什么 |
|---|---|---|
| `sigma2_q_xyz` | 0.12 | 位置/速度模型的过程噪声（平动） |
| `sigma2_q_yaw` | 4.0 | yaw 模型的过程噪声（自转，含 v_yaw） |
| `sigma2_q_r` | 0.9 | 半径 r 的过程噪声 |
| `r_xyz_factor` | 0.002 | 位置观测噪声基数（随距离缩放） |
| `r_yaw` | 0.04 | 装甲朝向角观测噪声 |
| `r_xy_delta_scale` | 0.45 | 距离差对 xy 观测噪声的放大系数 |
| `r_z_delta_scale` | 0.8 | 距离差对 z 观测噪声的放大系数 |
| `r_yaw_delta_scale` | 0.15 | 距离差对 yaw 观测噪声的放大系数 |

推荐起点：以现值为锚，每次只乘 2 或除 2（一个数量级内搜），不要一次加 10%。

### 2.2 症状 → 方向速查表

| 症状（看曲线） | 方向 | 理由 |
|---|---|---|
| 目标匀加速/急转，输出滞后一拍才跟上 | Q ↑（对应分量） | 模型太"倔"，不信目标真的在变 |
| 目标静止，速度三分量噪声大、不归零 | Q ↓（对应分量） | 模型太"软"，把观测噪声当成机动 |
| 输出位置/角度抖，云台跟着抖 | R ↑（对应分量） | 观测被过度信任，噪声直通输出 |
| "粘手"：目标动了输出迟迟不动，像粘住 | R ↓（对应分量） | 观测被过度怀疑，只信旧预测 |
| 小陀 v_yaw 迟迟不收敛到真值 | `sigma2_q_yaw` ↑ | yaw 模型跟不上自转 |
| 小陀 v_yaw 在真值附近嗡嗡振 | `sigma2_q_yaw` ↓ | 自转模型噪声过大 |
| 远距离抖、近距离正常 | `r_*_delta_scale` ↑ | 远处 PnP 观测本来就更差，该更不信 |

平动分量与 yaw 分量分开调：先调 `sigma2_q_xyz` + `r_xyz_factor`（看速度三分量），
再调 `sigma2_q_yaw` + `r_yaw`（看 yaw / v_yaw 曲线），最后微调三个 delta_scale。

### 2.3 测试动作与判据

1. **匀速平移**：手持装甲板匀速横移 2 s → 速度曲线应是一条平直线，无毛刺。
2. **急停**：匀速中突然定住 → 速度应在 0.2~0.3 s 内收敛到 0 附近，不过冲。
3. **匀速转小陀**（或手持板绕轴转）→ v_yaw 应快速爬到稳定值并保持。

判据：**速度无毛刺**（静止时 |v| 峰值不超过实际速度量级的 1/10），
急停过冲不超过实际速度的 1/3，滞后不超过 2~3 帧。三个同时满足才算调好；
只满足两个，说明 Q/R 平衡还差一轮，回到速查表继续。

---

## 3. 第三层：装甲切换与陀螺

这一层管两件事：装甲板 A 换到 B 时怎么接（跳变机制），以及小陀螺状态下
怎么把 v_yaw 和半径稳住。

### 3.1 跳变机制原理（一段话版）

整车旋转时，观测会从一块装甲"跳"到下一块。跟踪器用两个手段把跳变接稳：
一是 **dz 低通 + 限幅**：把两块装甲之间的 z 差（dz）用低通滤波慢慢学进来，
每帧最多走 `dz_max_step`，避免 z 突变导致弹道上下窜；二是 **半径锁定**：
从观测持续估计车体半径 r，并夹在 `[radius_min, radius_max]` 区间内，
跳变后用锁定半径把新装甲的位置"折"回同一辆车，几何不散架。

### 3.2 参数速览

| 参数 | 现值 | 管什么 | 调大 | 调小 |
|---|---|---|---|---|
| `dz_lpf_alpha` | 0.2 | dz 低通系数（越大跟得越快） | z 适应快、易引入跳变尖峰 | z 适应慢、长期偏差 |
| `dz_max_step` | 0.012 | 每帧 dz 最大修正量（m） | 吸收大 z 差快 | 抑制 z 窜动 |
| `min_jump_yaw_diff` | 1.35 | 触发装甲跳判定的 yaw 差下限（rad） | 大动作才算跳 | 小角变化也判跳（易误触发） |
| `min_jump_interval` | 0.12 | 两次跳判定的最小间隔（s） | 防连跳更严 | 允许快速连跳（小陀需要） |
| `radius_min` | 0.12 | 半径夹持下限（m） | 允许更小的车 | 强制半径不小于该值 |
| `radius_max` | 0.30 | 半径夹持上限（m） | 允许更大的车 | 强制半径不超过该值 |
| `max_match_distance` | 0.75 | 新观测与预测匹配的距离门限（m） | 匹配宽松 | 匹配严格 |
| `max_match_yaw_diff` | 1.0 | 新观测与预测匹配的 yaw 门限（rad） | 匹配宽松 | 匹配严格 |

推荐起点：`dz_lpf_alpha` 0.1~0.3；`dz_max_step` 0.005~0.02；
`min_jump_yaw_diff` 1.2~1.5；`min_jump_interval` 0.1~0.2（经验起点，需实测）。

### 3.3 反小陀专项

目标小陀时看两件事：

1. **v_yaw 收敛**：Foxglove 上 v_yaw 曲线应在小陀启动后 0.5 s 内收敛到稳定值
   （与目标实际转速一致，符号正确），且不随装甲切换周期性回甩。
   收敛慢 → `sigma2_q_yaw` ↑（§2）；切换瞬间 v_yaw 打摆 → `min_jump_interval` 检查。
2. **半径稳定**：日志出现 `Radius locked: current=...` 后，半径应贴住真值不振荡。
   半径顶到 `radius_min`/`radius_max` 边界 → 车真值不在区间内，先改区间再谈其他。

### 3.4 测试动作：正反小陀

1. 目标正转小陀 5 s → 反转小陀 5 s → 交替。
2. 看曲线：v_yaw 在换向后 0.5 s 内翻符号并稳住；z 曲线无阶跃毛刺；
   装甲切换点（yaw 曲线折返处）输出不突跳。

### 3.5 症状 → 方向表

| 症状 | 方向 |
|---|---|
| 装甲跳变瞬间弹道上下窜 | `dz_max_step` ↓、`dz_lpf_alpha` ↓ |
| 换装甲后 z 长期偏一截不回来 | `dz_lpf_alpha` ↑、`dz_max_step` ↑ |
| 小陀时频繁误判跳、日志 Armor jump 刷屏 | `min_jump_yaw_diff` ↑、`min_jump_interval` ↑ |
| 小陀转速快时漏掉真实跳变、目标"丢"一下 | `min_jump_interval` ↓、`min_jump_yaw_diff` ↓ |
| 大车（英雄）半径被削小、预测点内偏 | `radius_max` ↑ |
| 观测和目标对不上、日志 No matched armor 频繁 | `max_match_distance` ↑（但别超 1.0） |

`max_match_distance` / `max_match_yaw_diff` 是"认错人"和"不认人"的权衡：
门限开太大，隔壁车的装甲会被当成自家目标的观测拉进来；开太小，正常观测被拒。
现值 0.75 / 1.0 是常规步兵场景的折中，没有匹配问题就不要动。

---

## 4. 第四层：ZUPT 与 NIS（默认即可）

这一层是自适应保险丝，出厂值已经合理，**没证据不动**。

- **ZUPT**（零速修正）：目标被判为"静止"时，把速度估计往 0 压，消除静止漂移。
- **NIS**（一致性监测）：滑窗检查滤波残差是否超界，超界率过高说明滤波发散，
  触发重置。日志特征字符串：`NIS divergence detected!`。

### 4.1 参数速览

| 参数 | 现值 | 管什么 |
|---|---|---|
| `zupt_enabled` | true | ZUPT 总开关 |
| `zupt_speed_threshold` | 0.35 | 判"静止"的速度上限（m/s） |
| `zupt_yaw_rate_threshold` | 0.35 | 判"静止"的角速度上限（rad/s） |
| `zupt_position_diff_threshold` | 0.08 | 判"静止"的位置抖动上限（m） |
| `zupt_min_still_frames` | 4 | 连续静止多少帧才触发 |
| `zupt_velocity_scale` | 0.35 | 触发时速度向 0 的压缩比例 |
| `nis_window_size` | 50 | NIS 滑窗帧数 |
| `nis_threshold` | 9.49 | 单帧 NIS 报警门限（卡方分位数） |
| `nis_failure_rate_threshold` | 0.4 | 窗内超标比例超过它算发散 |
| `nis_cooldown_after_jump` | 5 | 装甲跳变后 NIS 检测暂停帧数 |
| `max_dt` | 1.0 | 两帧间最大允许 dt（s），超过直接复位 |

### 4.2 什么日志信号才需要动

只在看到以下证据时才考虑动这一层，否则保持默认：

1. **频繁 NIS reset**：前台跑时终端（或托管时 `journalctl -u rm-autoaim |
   grep "NIS divergence"`）每分钟刷好几条 → 先回 §2 把 Q/R 调干净（NIS 报警
   多半是 Q/R 失配的下游症状）；
   Q/R 没问题仍然误报 → `nis_failure_rate_threshold` 适度 ↑。
2. **ZUPT 误触发**：目标明明在慢速挪动（< 0.35 m/s），速度曲线被周期性压到 0 →
   `zupt_speed_threshold` ↓；反之目标真静止但速度漂移压不住 → 该阈值可 ↓ 一点
   让 ZUPT 更容易介入，或 `zupt_velocity_scale` ↓ 压得更狠。

判据：目标静止 1 s 后速度漂移归零、缓慢移动时速度曲线不被周期性削平，
两条同时成立就别再动。

---

## 5. rune 参数块

能量机关（大符）解算参数，在 JSON 的 `rune` 块：

| 参数 | 现值 | 说明 |
|---|---|---|
| `bullet_speed` | 28.0 | **必须与实测弹速一致**。打符命中率对这个值最敏感：弹速错了，空气阻力模型外推的全部落点都是错的。每场赛前用测速器实测，把均值填进来 |
| `gravity` | 9.8 | 重力加速度，默认即可 |
| `compensator_type` | "resistance" | 弹道补偿类型（空气阻力模型），保持默认 |
| 其余（`angle_offset_thres` 等） | — | 默认即可，无实测证据不动 |

---
## 6. 工具速查

### 6.1 Foxglove 曲线组合表

连接 `ws://<车载机IP>:8765`（开关默认全开，见 §0.2 与 STARTUP.md §6），按调试目标组面板：

| 调什么 | 拉什么量 | 期望形态 |
|---|---|---|
| 进出稳定（§1） | `/tracker_state` · tracking 位 | 上目标变 1，松手按阈值延时变 0 |
| 平动滤波（§2） | `/tracker_pos` · xc/yc/za 轨迹 | 匀速平、静止归零、急停收敛 |
| 自转滤波（§2/§3） | `/tracker_state` · yaw + v_yaw 同图 | yaw 锯齿稳、v_yaw 平直 |
| 一致性（§4） | `/tracker_state` · nis | 低位波动，无持续超 9.49 的平台 |
| 3D 复核 | 3D 面板订阅 `/scene_track`（frame=odom） | 装甲板位姿连续、跳变不瞬移 |
| 检出质量 | `/image_front`（画框）+ `/det_metrics_front` · det_count | 框贴边稳定、det_count 无闪断 |

Raw Messages 面板用来核对字段名与原始值；Plot 看趋势。

### 6.2 日志关键词

未装自启直接看前台终端；systemd 托管时用 journalctl：

```bash
# 前台跑并过滤（未装自启）：
./output/app 2>&1 | grep -E "NIS|ZUPT|Armor jump|Radius locked|Predictive pair|Reset State|No matched"
# systemd 托管：
journalctl -u rm-autoaim -f | grep -E "NIS|ZUPT|Armor jump|Radius locked|Predictive pair|Reset State|No matched"
```

| 日志串 | 含义 |
|---|---|
| `NIS divergence detected!` | 滤波一致性报警（§4） |
| `Armor jump! pair=` | 发生装甲跳变切换 |
| `Radius locked: current=` | 半径锁定值刷新 |
| `Predictive pair switch: face_angle=` | 预测性对面装甲切换 |
| `Reset State!` / `Tracker reset!` | 状态机复位 |
| `No matched armor found!` | 观测未匹配上预测 |

### 6.3 串口 0xA5 抓包

怀疑收发链路（同步误差、数据错位）时，用 `scripts/pty_serial_harness.sh` 的思路：
停掉主程序，把 pty 对接到 ReceiveDecoder 的 device 上，往 pty 里灌构造的 0xA5 帧，
看日志解出的姿态是否符合预期。属于链路排障，不属参数调参，但调参前先排除这一环。

### 6.4 单测兜底

改了参数怀疑碰坏了行为，跑滤波相关单测兜底：

```bash
ctest --test-dir build -R "ekf|ukf" --output-on-failure
```

---

## 7. 常见故障速诊表

| 症状 | 可能参数（按检查顺序） | 检查顺序 |
|---|---|---|
| 装甲跳变致弹道上下窜 | `dz_max_step` → `dz_lpf_alpha` → `min_jump_yaw_diff` | §3 组：先压 step，再看低通，最后查误触发 |
| 小陀打不中，v_yaw 不稳 | `sigma2_q_yaw` → `min_jump_interval` → `radius_min/max` | §2 yaw → §3：先收敛再看切换，半径别顶边界 |
| 目标静止时云台微抖 | `sigma2_q_xyz` → `r_xyz_factor` → ZUPT 组 | §2：Q↓ / R↑ 压噪声；仍抖再查 ZUPT 是否失效 |
| 跟踪滞后，甩枪跟不上 | `sigma2_q_xyz` → `r_xyz_factor` → `max_prediction_duration` | §2：Q↑ / R↓ 松滤波；§1 预测时长不够也表现为滞后 |
| 遮挡恢复就重跟 | `lost_time_thres` → `max_prediction_duration` | §1 组：先延丢失保持，再延纯预测 |
| 隔壁车观测被拉进来 | `max_match_distance` → `max_match_yaw_diff` → `tracking_thres` | §3 匹配门限收紧 + §1 进门加严 |
| 日志频繁 NIS divergence | Q/R 全组 → `nis_failure_rate_threshold` | §4：先治 Q/R 失配，再考虑放宽报警 |
| 换装甲后 z 长期偏移 | `dz_lpf_alpha` → `dz_max_step` | §3 组：加快 dz 学习 |

---

## 8. 附录：参数完整参考表

`config/plugins/TrackerManager.json` 全参数，一层一行。"层"为本指引的调参分层。
不确定语义的顶层外参字段（`target_frame`、`camera_info_path`、`gimbal_to_camera_optical`）
属标定/装配范畴，不在本指引调参范围内，列出但不给调法。

### 8.1 顶层

| 名称 | 现值 | 量纲 | 层 | 语义 |
|---|---|---|---|---|
| `target_frame` | "odom" | - | 标定 | 目标位姿输出的参考坐标系 |
| `camera_info_path` | "config/plugins/camera_info.yaml" | - | 标定 | 相机内参文件路径 |
| `gimbal_to_camera_optical` | xyz [0.15, 0.0, -0.01] / rpy [...] | m / rad | 标定 | 云台到相机光轴的外参 |
| `max_armor_distance` | 10.0 | m | 预过滤 | 超过此距离的装甲不进跟踪 |
| `max_armor_pitch` | 0.6 | rad | 预过滤 | 超过此倾角的装甲不进跟踪 |
| `filter_type` | "ukf" | - | 滤波 | 滤波器类型 |
| `ukf_alpha` | 0.001 | - | 滤波 | UKF 采样点散布参数，勿动 |
| `ukf_beta` | 2.0 | - | 滤波 | UKF 高斯先验权重参数，勿动 |
| `ukf_kappa` | 0.0 | - | 滤波 | UKF 二次尺度参数，勿动 |

### 8.2 ekf 块（第二层）

| 名称 | 现值 | 量纲 | 语义 |
|---|---|---|---|
| `sigma2_q_xyz` | 0.12 | (m/s²)² 量级 | 平动过程噪声方差 |
| `sigma2_q_yaw` | 4.0 | (rad/s²)² 量级 | 自转过程噪声方差 |
| `sigma2_q_r` | 0.9 | m² 量级 | 半径过程噪声方差 |
| `r_xyz_factor` | 0.002 | m² | 位置观测噪声基数 |
| `r_yaw` | 0.04 | rad² | yaw 观测噪声方差 |
| `r_xy_delta_scale` | 0.45 | 无量纲 | 距离差放大 xy 观测噪声的系数 |
| `r_z_delta_scale` | 0.8 | 无量纲 | 距离差放大 z 观测噪声的系数 |
| `r_yaw_delta_scale` | 0.15 | 无量纲 | 距离差放大 yaw 观测噪声的系数 |

### 8.3 tracker 块

| 名称 | 现值 | 量纲 | 层 | 语义 |
|---|---|---|---|---|
| `tracking_thres` | 5 | 帧 | 一 | 进入 TRACKING 所需连续命中帧数 |
| `lost_time_thres` | 1.0 | s | 一 | 普通目标丢失保持时长 |
| `lost_time_thres_outpost` | 0.5 | s | 一 | 前哨站丢失保持时长 |
| `lost_time_thres_balance` | 0.4 | s | 一 | 平衡步兵丢失保持时长 |
| `max_prediction_duration` | 0.3 | s | 一 | 丢失后纯预测最长时长 |
| `max_dt` | 1.0 | s | 四 | 帧间最大 dt，超过则复位 |
| `max_match_distance` | 0.75 | m | 三 | 观测-预测匹配距离门限 |
| `max_match_yaw_diff` | 1.0 | rad | 三 | 观测-预测匹配 yaw 门限 |
| `dz_lpf_alpha` | 0.2 | 无量纲 | 三 | 装甲间 dz 低通系数 |
| `dz_max_step` | 0.012 | m | 三 | dz 每帧最大修正量 |
| `min_jump_yaw_diff` | 1.35 | rad | 三 | 判定装甲跳的 yaw 差下限 |
| `min_jump_interval` | 0.12 | s | 三 | 两次跳判定的最小间隔 |
| `radius_min` | 0.12 | m | 三 | 半径夹持下限 |
| `radius_max` | 0.30 | m | 三 | 半径夹持上限 |
| `zupt_enabled` | true | - | 四 | ZUPT 开关 |
| `zupt_speed_threshold` | 0.35 | m/s | 四 | 判静止的速度上限 |
| `zupt_yaw_rate_threshold` | 0.35 | rad/s | 四 | 判静止的角速度上限 |
| `zupt_position_diff_threshold` | 0.08 | m | 四 | 判静止的位置抖动上限 |
| `zupt_min_still_frames` | 4 | 帧 | 四 | 触发 ZUPT 所需连续静止帧数 |
| `zupt_velocity_scale` | 0.35 | 无量纲 | 四 | ZUPT 触发时速度压缩比例 |
| `nis_window_size` | 50 | 帧 | 四 | NIS 滑窗长度 |
| `nis_threshold` | 9.49 | - | 四 | 单帧 NIS 报警门限 |
| `nis_failure_rate_threshold` | 0.4 | 无量纲 | 四 | 窗内超标比例门限 |
| `nis_cooldown_after_jump` | 5 | 帧 | 四 | 跳变后 NIS 暂停帧数 |

### 8.4 rune 块

| 名称 | 现值 | 量纲 | 语义 |
|---|---|---|---|
| `compensator_type` | "resistance" | - | 弹道补偿类型 |
| `gravity` | 9.8 | m/s² | 重力加速度 |
| `bullet_speed` | 28.0 | m/s | 弹速，须与实测一致 |
| `angle_offset_thres` | 0.78 | rad | 大符角度判定偏移阈值 |
| `lost_time_thres` | 0.5 | s | 符丢失保持时长 |
| `auto_type_determined` | true | - | 大小符类型自动判定开关 |
| `ekf_q` | [4e-4, 1e-4, 1e-4, 1e-4] | - | 符 EKF 过程噪声（4 维） |
| `ekf_r` | [0.04, 0.01, 0.01, 0.01] | - | 符 EKF 观测噪声（4 维） |

---

*本指引所有推荐范围均为经验起点，需实测校正。参数语义以源码实现为准。*
