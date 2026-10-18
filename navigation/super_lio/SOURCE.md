# Super-LIO source baseline

This directory is a **verbatim source-only import** of the owner-approved
actual-car Super-LIO implementation. No topic, frame, parameter, or code
adaptation is part of this import; adaptation happens in Task 11.

## Provenance

- Source tree: `sentry_526night (superlio)` —
  `rm_navigation_526/Super-LIO-ros2/src/`
- Authoritative Git commit: `f7997ba6f686869810d1fec0e13cf92ede226f88`
  (`Initial commit: sentry_526night navigation + vision + behavior stack`)
- The `(副本)` owner tree is byte-identical to this Git tree for the
  Super-LIO sources (Task 22 dual-source verification).
- Upstream authors: LS.Wang <lswang@mail.ecust.edu.cn> (package maintainer);
  Super-LIO is derived from the open-source
  [Super-LIO](https://github.com/ECNU-Autonomous-Robotics-Lab/Super-LIO)
  project lineage. Copyright headers in individual files are preserved.

## License

Both imported packages declare **GPLv3** in their `package.xml`. The
`sentry_hardware_bridge`, `fake_vel_transform`, and HERO navigation packages
of this repository keep their own licenses; integrating this GPLv3 estimator
source tree carries the corresponding obligations and is recorded here
deliberately rather than silently relicensed.

## Contents

- `basic/` — utility package (manifold, buffers, math, logging) required by
  the estimator.
- `super_lio/` — the estimator, `livox_ros_driver2`-coupled ROS wrapper,
  interfaces (`CloudPose`, `CloudPose2`), launch/config/rviz files.
- `import_manifest.json` — machine-readable path + SHA-256 manifest of every
  imported file, validated by `scripts/validate_lio_imports.py`.

## Excluded by policy

Build products (`build/ install/ log/`), point clouds/maps, and bag data are
excluded. The upstream `super_lio/logs` and `super_lio/map` directories
contain only `.gitignore` files, which are kept to prevent future artifact
noise.

## Known upstream properties (recorded, not changed in this import)

- `super_lio/CMakeLists.txt` compiles `-DROOT="${CMAKE_CURRENT_SOURCE_DIR}/"`
  and reads map/relocation assets from the source tree.
- `super_lio` depends on `livox_ros_driver2`, `basic`, `pcl_ros`, `TBB`,
  `glog`; C++20 is required.
- Config/launch files reference legacy real-car topics, frames, and device
  IPs; adaptation to the normalized HERO contract is Task 11 work.

## Local deviations

- 2026-09-07: flipped SENTRY_LIVOX_DRIVER default from OFF to ON (this workspace targets MID360 sentry hardware).
