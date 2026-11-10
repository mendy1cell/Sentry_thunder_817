// Copyright 2026 HERO Sentry maintainers
// Licensed under the Apache License, Version 2.0
//
// Returns that must not reach the estimator or the registered cloud:
//  * "no return" slots: about 29% of the points in a Livox Mid-360 frame are exactly (0, 0, 0);
//  * self returns: another ~3% of the non-zero returns come from the sensor's own mount and the
//    gimbal structure, closer than ~0.15 m (none beyond 0.3 m in the on-site bags).
// The estimator shifts every point by the lidar->base transform (~0.6 m up) BEFORE its
// min_distance check, so both kinds land ~0.6 m from base_link, pass min_distance (0.5 m) and
// become a thin trail of points that follows the car at lidar height in cloud_registered and in
// saved maps. Drop them where the cloud is read, in the lidar frame.

#pragma once

namespace rose_nav::lm {

// Mid-360 blind zone is 0.1 m; nothing useful is closer than the sensor's own mount.
constexpr float kMinLidarRange = 0.3f;

inline bool is_invalid_return(float x, float y, float z) {
    return x * x + y * y + z * z < kMinLidarRange * kMinLidarRange;
}

} // namespace rose_nav::lm
