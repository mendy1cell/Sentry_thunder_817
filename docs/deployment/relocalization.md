# Cold-start relocalization operation

## Choosing the path at boot

`relocalization` supports only `none` and `small_gicp`.

```bash
ros2 launch hero2025_nav_bringup modes_launch.py \
  mode:=hardware_smoke relocalization:=small_gicp \
  prior_map:=/data/maps/prior.pcd
```

`prior_map` is a single `.pcd` file path. Any other value (including a
directory) fails the launch before any node starts.

Default (`none`) keeps pure odometry with the backend in `odom` frame and a
bringup-level identity `map -> odom` publisher (canonical chain
`map -> odom -> base_link`); map origin = boot pose.

## Small_gicp path

1. Boot with `init_pose` at the approximate field position (spawn-point
   prior), or publish `PoseWithCovarianceStamped` to `/initialpose` (RViz 2D
   Pose Estimate).
2. Watch the node log and `/localization/state` (`<STATE>: <reason>`):
   `INITIALIZING` publishes no `map -> odom`; after the first accepted
   alignment the state is `NORMAL` and `/localization/pose_trusted` is
   `true`. Every state transition is logged at INFO with its reason.
3. Correction jump limits (`max_registration_translation_correction`,
   `max_registration_yaw_correction`) prevent runaway updates; tracking
   observations also pass a statistical gate (see the package README).
4. `SUSPECT` holds the last trusted `map -> odom` while recoveries run;
   `LOST` (LIO restart, divergence, failed recoveries) freezes `map -> base`
   at the last trusted pose and `/localization/pose_trusted` turns `false`.
   After a LIO restart the node seeds itself from the last trusted
   `map -> base`; if that fails, re-publish `/initialpose`.

## Global relocalization (temporarily unavailable)

The former zero-initial-guess global localizer and the `auto` escalation
mode have been removed. Until their replacement lands there is no automatic
global relocalization: the initial pose must come from `init_pose` / the
spawn-point prior or from RViz `/initialpose`, and a lost lock is recovered
by re-publishing `/initialpose`. A Scan Context based global relocalization
is planned.

## Failure modes

> TODO: `fake_vel_transform` has no reference-yaw jump guard. At the moment
> relocalization first converges, `map -> odom` can jump by a large angle and
> the next command cycle may carry a direction error until the next plan
> update. Keep the robot stationary through the first accepted update (see
> the step above); a rate-limited yaw-jump guard is a future hardening item
> and matches the real-car behavior, which also lacks it.

### Failure-mode checklist

- No prior map / missing file: launch fails closed before node start.
- small_gicp keeps rejecting (e.g. wrong initial pose): the state goes
  `SUSPECT` and then `LOST` (`/localization/pose_trusted` = `false`) with
  `map -> base` frozen; re-publish `/initialpose` to re-seed manually.
- After relocation, keep the robot stationary for the first accepted
  update; verify `map -> odom` stability before arming motion.
