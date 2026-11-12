// Copyright 2026 HERO Sentry maintainers
// Licensed under the Apache License, Version 2.0
//
// 任务 2.3：障碍来源选择（纯函数，便于不起 ROS 图单测）。
#ifndef PB_MINCO_SMOOTHER__OBSTACLE_SOURCE_HPP_
#define PB_MINCO_SMOOTHER__OBSTACLE_SOURCE_HPP_

#include <cstdint>
#include <memory>
#include <string>

#include "dog_map/snapshot_registry.hpp"

namespace pb_minco {

enum class ObstacleSourceChoice {
    Costmap,           ///< 走 costmap_raw
    Snapshot,          ///< 走 dog_map 进程内快照
    FallbackNoSnapshot,  ///< 请求了快照但 registry 为空（dog_map 不在同进程）→ costmap
    FallbackStale      ///< 请求了快照但已过期 → costmap
};

inline ObstacleSourceChoice chooseObstacleSource(
    const std::string& source,
    const std::shared_ptr<const dog_map::OccSnapshot>& snap, int64_t now_ns,
    double max_age_s) {
    if (source != "dog_map_shared") return ObstacleSourceChoice::Costmap;
    if (!snap) return ObstacleSourceChoice::FallbackNoSnapshot;
    if (max_age_s > 0.0 &&
        (now_ns - snap->stamp_ns) > static_cast<int64_t>(max_age_s * 1e9)) {
        return ObstacleSourceChoice::FallbackStale;
    }
    return ObstacleSourceChoice::Snapshot;
}

}  // namespace pb_minco

#endif  // PB_MINCO_SMOOTHER__OBSTACLE_SOURCE_HPP_
