# Small Point LIO source extraction

This package is a **minimal source-only extraction** of the Small Point LIO
localization backend from the owner-provided reference repository
`batch and small point lio plus` (package `rose_navigation`, reference Git
commit `ad527217ccc0b065b63cf1d9645a26968994ea5c`).

Only the localization backend is extracted; the Rose map and planner stack is
intentionally out of scope. No topic, frame, or parameter normalization is
part of this extraction; adaptation to the normalized HERO contract happens
in the following task.

## Extraction scope

Included verbatim from the reference:

- `src/lm/` — Small Point LIO estimator (ESKF, iVox/OctVox map, lidar
  adapters, ROS node). Namespace `rose_nav::lm` is preserved.
- `src/utils/{io,lock_queue,mapping,rcl_tf,rclcpp_parameter_node,utils}` —
  the shared utilities actually included by `src/lm`.
- `3rdparty/ankerl` (unordered_dense, MIT/BSD dual-licensed) and
  `3rdparty/liblzf` (liblzf, BSD) — the only third-party libraries used.
- `config/mid360_lm.yaml`, `LICENSE.txt` (MIT, Copyright (c) 2026 hyheiyue).

Deliberately excluded (and rejected by the import validator):

- `src/map/`, `src/planner/` — the Rose mapping/planning stack.
- `src/utils/pc_pub.hpp` (depends on small_gicp) and
  `src/utils/atomic_vec.hpp` (planner-only).
- `3rdparty/backward-cpp`.
- Build dependencies OSQP/OsqpEigen, small_gicp, OpenCV — unused by `src/lm`.
- The upstream launch file's identity static TF
  `base_link -> livox_frame`: static transforms belong to the robot
  profile/robot_state_publisher, and only the selected localization backend
  owns dynamic TF.

## Local adaptations (recorded in the manifest)

- `src/param_deliver.h.in` — the upstream injected the package SOURCE root
  (`@CMAKE_CURRENT_SOURCE_DIR@`) and wrote PCD output under `src/pcd/`. The
  extraction resolves a runtime output directory instead: `SENTRY27_LIO_OUTPUT_DIR`
  when set, otherwise `~/.ros/small_point_lio`.
- `launch/mid360_lm.launch.py` — rewritten to launch the extracted package
  without the identity static TF (see above).
- `package.xml`, `CMakeLists.txt` — new build description for the extracted
  package named `small_point_lio`; the LIVOX CustomMsg adapter is optional
  (`SENTRY_LIVOX_DRIVER`, mirroring the upstream `HAVE_LIVOX_DRIVER` QUIET
  find).

## License

MIT (upstream `LICENSE.txt`, Copyright (c) 2026 hyheiyue). Individual files
preserve their own headers, including the Open3D-derived MIT implementation
in `src/utils/io/pcd_io.h`.

## Local deviations

- 2026-09-07: flipped SENTRY_LIVOX_DRIVER default from OFF to ON (this workspace targets MID360 sentry hardware).
