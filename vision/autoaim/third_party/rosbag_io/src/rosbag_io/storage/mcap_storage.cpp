/**
 * This file is part of rosbag_io, a lightweight rosbag I/O and conversion library.
 * Copyright (C) 2026 Yingjie Huang
 * SPDX-License-Identifier: MIT
 */

// This file is intentionally minimal.
// It defines MCAP_IMPLEMENTATION to include the MCAP library implementation.
// DO NOT DELETE THIS FILE - it is required for linking with the MCAP library.

#define MCAP_IMPLEMENTATION
#include <mcap/reader.hpp>
#include <mcap/types.hpp>
#include <mcap/writer.hpp>
