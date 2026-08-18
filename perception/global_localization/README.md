# 全局重定位（第二梯队）

`shinji/`：TEASER++ 粗配准 + small_gicp 精配准 + 动态点滤除（GPLv3，
出处与改动见 `shinji/SOURCE.md`）。

- 订阅 `/localization/cloud_registered`（odom 帧），对三张先验 PCD
  （origin/filtered/features）求解 `map→odom`；
- 零初值冷启动；`/localization/relocalize` 服务触发重新求解；
- 先验地图目录缺失/为空 fail-closed；
- 在 auto 模式不发 TF（结果只作种子供监督节点喂回第一梯队）。

启动：`relocalization:=shinji` 或 `relocalization:=auto`（见 `STARTUP.md`）。
