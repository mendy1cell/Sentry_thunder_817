# Sentry27 bringup and bounded hardware smoke

Status: **BLOCKED until the seven hardware facts below are collected on the
validated target robot.** This document is the complete procedure to execute
the moment the profile validates; nothing here claims the smoke has run.

## Blocked on (exact Task 3 unresolved set)

1. `firmware.version` — MCU firmware binary identity.
2. `serial.stable_symlink` — a persistent `/dev/serial/by-id/<name>` plus the
   matching `serial.serial_number`/VID/PID inventory.
3. `serial.data_bits` — wire data-bits evidence (8 not yet proven).
4. `chassis.watchdog_timeout` — a measured hardware watchdog timeout.
5. `time_sync.method` / `time_sync.status` — PTP/NTP method and live status.
6. `cameras[0].serial_number` + dynamic gimbal extrinsic — camera identity.
7. Validated `sentry27.yaml` with `configured: true` (currently
   `configured: false` by design until the items above exist).

> **Fail-closed verification (task-10 baseline).** Each of the seven facts
> was removed individually from a fully valid profile copy and the validator
> (`scripts/validate_robot_profile.py`) failed every time naming exactly the
> missing field; flipping `configured: true` alone with all facts still null
> reproduces the full rejection list of the checked-in profile. Evidence:
> `.omo/evidence/task-10-robot-package-integration.md` §3.

## Prerequisites (all fail-closed otherwise)

- `python3 scripts/validate_robot_profile.py
  navigation/hero2025_nav_bringup/config/robot_profiles/sentry27.yaml` PASS
  (exit 0) on the production profile.
- `python3 scripts/runtime_contract_validation.py` exit 0.
- `ros2 launch hero2025_nav_bringup modes_launch.py mode:=disabled` exits
  with no nodes.

> **Top-level entry (task 9).** The unified surface
> `ros2 launch hero2025_nav_bringup sentry_bringup.launch.py mode:=integrated`
> (without `device_path`) maps to `modes_launch mode:=hardware_smoke` plus the
> vision-target and decision composition, so the profile gate and the bounded
> smoke procedure below apply unchanged: with `sentry27.yaml` still
> `configured:false`, integrated refuses to start before opening the serial —
> the BLOCKED boundary is identical. `mode:=integrated device_path:=/dev/pts/N`
> instead selects bench_loopback (PTY) semantics.
- Preflight (each check is a separate step; abort on first failure):
  1. Graph: exactly one backend node, one `/localization/odometry` publisher,
     one `/control/chassis_cmd_vel` publisher (fake_vel_transform), one
     subscriber + MCU writer (hardware_bridge).
  2. Profile: validated profile path, configured true, by-id device exists
     and is a symlink to a character device.
  3. TF: `ros2 run tf2_ros tf2_echo map base_link` returns a transform with
     rate within the configured timeout.
  4. Clock: `chronyc tracking`/PTP status per `time_sync.method`.
  5. Device: `stty -F /dev/serial/by-id/<name>` matches 115200 8N1.

## Bounded smoke procedure (wheels unloaded / test stand)

- Step 0: wheels unloaded, physical E-stop verified, observer at the stop.
- Step 1: launch `mode:=hardware_smoke` with the validated profile. The
  bridge must write the exact watchdog-zero frame at startup (verify on the
  serial recorder) and stay within profile limits.
- Step 2: bounded run — 60 s max, start the opt-in synthetic fixture with
  `bench_fixture:=true`; it supplies `test_command_source` and
  `bench_reference_source` only for this bounded procedure. The default
  `hardware_smoke` launch leaves that fixture disabled and sends zero frames.
  Keep `max_linear 0.5`, `max_angular 1.0`. Record the serial stream, `ros2 bag
  record -a`, and `ros2 topic echo /localization/odometry` for the whole run.
- Step 3: verify the watchdog — stop the command source and confirm the MCU
  receives one exact positive-zero frame within the configured timeout, then
  no further bytes.
- Step 4: explicit stop — send the stop command; confirm zero output and the
  bridge remains in a stopped state.
- Step 5: repeat Steps 1-4 for the second backend (super_lio then
  small_point_lio; one backend at a time, never both).
- Step 6: final zero command, collect `/tmp/sentry27-smoke-<date>/` with
  bags, serial hex logs, and `nav_analysis.json` via
  `scripts/verification/verify_acceptance.sh --backend <backend>`.

## Stop / disable

- `ros2 launch hero2025_nav_bringup modes_launch.py mode:=disabled` is the
  default; it launches nothing and leaves the chassis unpowered from ROS.
- Physical stop is always E-stop first, then the ROS stop.

## Log collection

- `~/.ros/log/` (launch logs), the serial recorder hex dump, the recorded
  bag, and the verification reports. Tag each with the backend label and the
  git commit (`git rev-parse HEAD`).

## Cold-start relocalization (arbitrary pose boot)

The bringup accepts `relocalization:=none|small_gicp|shinji|auto`
(default `none` = pure odometry, map origin at the boot pose).

- `relocalization:=small_gicp` — first-tier GICP relocalization. Requires
  `prior_map:=/path/to/prior.pcd` and an initial guess (`init_pose`
  parameter, RViz `/initialpose`, or the one-shot seed topic
  `/localization/map_to_odom_seed`). The node publishes `map -> odom` only
  after GICP acceptance gates pass (inliers/mean error/ground plane/jump
  limits); rejected attempts keep the last accepted transform.
- `relocalization:=shinji` — second-tier global localization (TEASER++
  feature matching + GICP refinement, zero initial guess).
  `prior_map` must be a DIRECTORY containing globalmap_origin.pcd,
  globalmap_filtered.pcd, and globalmap_features.pcd (preprocess with
  `thirdparty/preprocess` after recording the field map). Publishes
  `map -> odom` and offers `/localization/relocalize`.
- `relocalization:=auto` — gradient escalation: small_gicp runs normally
  and publishes accept/reject status; after 5 consecutive rejections the
  `relocalization_supervisor` takes the freshest shinji result and feeds
  it back as a seed to small_gicp, which then resumes cheap tracking.

In every mode the backend runs `world_frame:=odom` (publishes
`odom -> base_link`), keeping the canonical `map -> odom -> base_link`
chain (task 6). `map -> odom` is owned by the relocalization node alone
when relocalization != none, or by the bringup identity publisher when
`relocalization:=none`. Missing/unreadable prior maps fail the launch
before any node starts.
Actual convergence quality needs the field's prior map and real scans.
