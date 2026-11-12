# Third-Party Notice: rosbag_io

## Provenance

- **Upstream repository:** Yancey2023/rosbag_io (https://github.com/Yancey2023/rosbag_io.git)
- **Vendored tree:** upstream repo root → `third_party/rosbag_io/` (verbatim, excluding `.git/`)
- **Upstream commit:** `272a44492b5af51e1f97493e4e966b27532e09ca` (2026-08-31, verified clean)
- **Upstream license:** MIT License — Copyright (c) 2026 Yingjie Huang (see `LICENSE.txt`)

## Local deviations

None. The vendored tree is byte-identical to the upstream tree
(`diff -rq` against the upstream working tree is empty, excluding this
notice file and `3rdparty_downloads/`). Any future compile-required change
MUST be minimized and recorded here (file, line, reason).

## Notes

- Standalone C++20 library for reading/writing/converting ROS1 bag (V2.0),
  ROS2 SQLite3 (.db3) and MCAP files **without any ROS installation** —
  zero ROS dependency (ROS1 wire format and ROS2 CDR implemented in-tree,
  no rclcpp/rosbag2 typesupport).
- Built via `add_subdirectory(third_party/rosbag_io)` from the top-level
  `CMakeLists.txt`. Link consumers against the `rosbag_io` STATIC target;
  public headers are included as `#include "rosbag_io/reader.hpp"` etc.
- Embedding behavior (upstream design): `ROSBAG_IO_BUILD_TESTS` /
  `ROSBAG_IO_BUILD_EXAMPLES` default to OFF when not top-level, compiler
  settings are target-local, `BUILD_TESTING` is saved/restored, and its
  googletest FetchContent is guarded by `NOT TARGET GTest::gtest` (the host
  project's `find_package(GTest)` therefore takes precedence — no collision).
- **Configure-time downloads:** its own third-party deps (Fast-CDR v2.4.0,
  zstd, lz4, MCAP C++ v2.1.3, SQLite3 amalgamation 3.53.4.0) are fetched by
  CMake FetchContent (pinned URL+hash) into `third_party/rosbag_io/3rdparty_downloads/`
  (gitignored upstream and locally). First configure requires network access;
  the directory persists afterwards for offline rebuilds.
- Main API layers: `rosbag_io::Reader`/`Writer` (unified, format auto-detected),
  `rosbag_io::converter::Converter` (all six cross-format directions), and
  `decode_*` free functions (Imu / PointCloud2 / Image / Odometry / NavSatFix /
  GNSS family / Livox CustomMsg). Caveat: the low-level ROS1 reader supports
  only uncompressed (`none`) ROS1 chunks — bz2/lz4-compressed ROS1 bags throw.
