// Copyright 2026 HERO Sentry maintainers
// Licensed under the Apache License, Version 2.0
//
// A Livox Mid-360 frame contains "no return" slots as points at exactly (0, 0, 0)
// (about 29% of the points in the sentry's bags). They carry no information. The
// filter adds the lidar-to-base transform to every point before the min_distance
// check, so an empty slot lands on the lidar's own position (~0.6 m above base_link),
// passes min_distance (0.5 m) and shows up in cloud_registered as a clump of ~30% of
// all points that follows the car. Drop them where the cloud is read.

#pragma once

namespace rose_nav::lm {

inline bool is_invalid_return(float x, float y, float z) {
    return x == 0.0f && y == 0.0f && z == 0.0f;
}

} // namespace rose_nav::lm
