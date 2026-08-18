# Cold-start relocalization operation

## Choosing the path at boot

```bash
ros2 launch hero2025_nav_bringup modes_launch.py \
  mode:=hardware_smoke relocalization:=small_gicp \
  prior_map:=/data/maps/prior.pcd

ros2 launch hero2025_nav_bringup modes_launch.py \
  mode:=hardware_smoke relocalization:=shinji \
  prior_map:=/data/maps/field_map/

ros2 launch hero2025_nav_bringup modes_launch.py \
  mode:=hardware_smoke relocalization:=auto \
  prior_map:=/data/maps/field_map/
```

Default (`none`) keeps pure odometry with the backend in `odom` frame and a
bringup-level identity `map -> odom` publisher (canonical chain
`map -> odom -> base_link`); map origin = boot pose.

## Small_gicp path

1. Boot with `init_pose` at the approximate field position, or publish
   `PoseWithCovarianceStamped` to `/initialpose` (RViz 2D Pose Estimate).
2. Watch the node log: `GICP accepted` broadcasts `map -> odom`; `GICP
   rejected` keeps the previous transform.
3. Correction jump limits (`max_registration_translation_correction`,
   `max_registration_yaw_correction`) prevent runaway updates.

## Shinji path

1. Prepare the three prior maps with `thirdparty/preprocess` (see
   `navigation/global_localization/shinji/thirdparty/preprocess/`).
2. Boot anywhere; TEASER++ solves without an initial guess and publishes
   `map -> odom` on `/shinji/result`. In `relocalization:=shinji` the Shinji
   node also broadcasts TF; in `relocalization:=auto` it leaves TF ownership
   to small_gicp and publishes only the result topic.
3. Trigger `/localization/relocalize` (Empty service) to re-query.

## Auto escalation

`relocalization_supervisor` counts consecutive `small_gicp` rejections
(status on `/localization/reloc_status`). After `max_rejects` (default 5)
it republishes the freshest shinji result (within `result_timeout_s`,
default 5 s) to `/localization/map_to_odom_seed`; small_gicp resumes cheap
tracking from that seed. Escalation never fires on stale global results.
When no fresh result exists, the supervisor asynchronously calls
`/localization/relocalize`; the same `escalation_cooldown_s` rate-limits
these service calls. The state machine is pure logic and independently
testable. The supervisor is launched only by the top-level `modes_launch.py`
under `relocalization:=auto`.

## Failure modes

> TODO: `fake_vel_transform` has no reference-yaw jump guard. At the moment
> relocalization first converges, `map -> odom` can jump by a large angle and
> the next command cycle may carry a direction error until the next plan
> update. Keep the robot stationary through the first accepted update (see
> the step above); a rate-limited yaw-jump guard is a future hardening item
> and matches the real-car behavior, which also lacks it.

### Failure-mode checklist

- No prior map / empty directory: launch fails closed before node start.
- Shinji convergence fails on feature-poor scenes: supervisor blocks
  escalation and keeps counting; manual `/initialpose` remains available.
- After relocation, keep the robot stationary for the first accepted
  update; verify `map -> odom` stability before arming motion.
