# 导航性能优化待办

> 2026-10-20 导航代码审计后整理的优化想法，尚未实施。
> 以下均由读代码和配置推断，没有 profile 过，收益大小为估计。
> 实施前先在仿真里记一组基线（见第 1 节），改完用同样的方法对比。

---

## 1. 实施前：记录基线

在 `world:=rmul_2027` 的导航模式下记录：

```bash
ros2 launch hero2025_nav_bringup sim_launch.py mode:=navigation world:=rmul_2027 rviz:=true
```

- 各节点 CPU：`top -p $(pgrep -d, -f "controller_server|planner_server|dog_map")`
- dog_map 输出频率：`ros2 topic hz /rog_map/inf_occ`
- dog_map 每次更新耗时：日志已改为 DEBUG 级别，需要打开 DEBUG 才能看到
- MINCO 输出频率与单次求解耗时：`ros2 topic hz /plan`
  （话题名按 Nav2 默认值写，若做过 remap 以 `ros2 topic list` 为准）

## 2. 参数层面（对精度影响小）

| # | 改动 | 理由 | 注意 |
|---|---|---|---|
| 1 | 全局 costmap `resolution` 0.025 → 0.05 | dog_map 栅格本身是 0.05 m，0.025 只是把同一格拆成 4 份；栅格数约降到 1/4，costmap 更新、膨胀、Smac 搜索、发给 MINCO 的数据量同步减少 | 局部 costmap（5×5 m）保持 0.025；fast_layer 的 `cloud_resolution: 0.05` 不用改 |
| 2 | 局部 costmap `update_frequency` 20 → 10 Hz | dog_map 输出频率推测跟随雷达（约 10 Hz），20 Hz 有一半是重复计算；MPC 不读 costmap | 先用 `ros2 topic hz /rog_map/inf_occ` 确认输出频率 |
| 3 | 点云进 dog_map 前按 0.05 m 做 VoxelGrid 降采样 | 占据栅格也是 0.05 m，同一格内的多个点结果相同，只是多算射线 | 射线投射次数与 SOR 计算量明显下降 |
| 4 | dog_map `resolution_z` 0.01 → 0.02 | z 方向层数和射线步数约减半 | 地面分割阈值 0.091 m，仍可区分；在有台阶、斜坡的场地上看一眼分割效果 |
| 5 | `use_composition:=true` | controller、planner、smoother 间传 costmap 少一次序列化 | 一个节点崩溃会带着整个容器退出，放最后考虑 |

不建议动：

- MPC 的 50 Hz 控制频率：直接影响跟踪与急停反应
- dog_map 的 `half_map_size`：缩小会让障碍物出现得更晚
- MINCO 的 5 Hz 刷新：它是唯一负责避障的一层

## 3. 算法与通信层面（按性价比排序）

1. **dog_map 逐列扫描改位掩码**（精度不变）
   - [occ_map.cpp:170-185](../../navigation/dog_map/src/occ_map.cpp#L170-L185)
     对每个占据格在 z 方向从上往下、从下往上各扫一遍，再统计一次占据数。
     `resolution_z` 为 0.01，1 m 高共 100 层，每格最多约 300 次访问。
   - 每列维护位掩码（100 层可用两个 64 位整数），最高层、最低层、占据数分别用
     `clz`、`ctz`、`popcount` 计算，结果与现在逐位一致。
2. **dog_map 的 `time_list_` 从 `std::map` 换成数组**
   - 红黑树的插入、查找、删除为 O(log n)，遍历内存不连续，射线投射每帧都在往里插。
   - 换成 `unordered_map`，或与栅格同大小、记录帧号的数组，逻辑不变，变为 O(1)。
3. **`rog_map/inf_occ` 精简字段**
   - 当前是 XYZI 的 PointCloud2，局部与全局两个 costmap 的 fast_layer 各自反序列化一遍。
     fast_layer 只用 x、y，改成 XY 后消息约小一半。
   - dog_map 每次发送的是全部占据格，不是这一帧的变化量。
4. **MINCO 的 ESDF 复用**
   - MINCO 以 5 Hz 重算距离场，而 costmap 只以约 6 Hz 发布，常出现连续几次用同一份 costmap。
   - 记录 costmap 时间戳与 ROI，两者都没变就复用上次结果。
   - 未确认：`costmap_esdf_adapter` 里是否已有缓存，动手前先看代码。
5. **给 MINCO 换成小范围滚动 costmap**
   - 现在它读完整的全局 `costmap_raw`。MINCO 只用前方 8 m，可以提供 16×16 m、
     0.05 m 分辨率的滚动图。
   - 未确认：MINCO 对 costmap 的 frame 与范围有没有假设。
6. **更大的改动**
   - 改发 `nav_msgs/OccupancyGrid` 或只发变化格；或把 dog_map 做成组件节点，
     与 costmap 放进同一容器并开启 intra-process，彻底省掉序列化。

已经做得不错、不用动：

- QoS 已是 best_effort 加 keep_last(1)，旧帧直接丢弃
- costmap 的 `always_send_full_costmap: False`，只发增量
- MINCO 已有热启动（`warm_start.hpp`）

## 4. 建议顺序

先做参数层面的 1、2、3，再做算法层面的 1、2、3。这几项都集中在配置、dog_map 和
fast_layer 内，输出可以逐位与原来对比，容易验证，随时可退回。
