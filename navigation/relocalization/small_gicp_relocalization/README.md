# small_gicp_relocalization

[![License](https://img.shields.io/badge/License-Apache%202.0-blue.svg)](https://opensource.org/licenses/Apache-2.0)
[![Build](https://github.com/SMBU-PolarBear-Robotics-Team/small_gicp_relocalization/actions/workflows/build_and_test.yml/badge.svg?branch=main)](https://github.com/SMBU-PolarBear-Robotics-Team/small_gicp_relocalization/actions/workflows/build_and_test.yml)

A simple example: Implementing point cloud alignment and localization using [small_gicp](https://github.com/koide3/small_gicp.git)

Given a registered pointcloud (based on the odom frame) and prior pointcloud (mapped using an external LIO or similar tool), the node will calculate the transformation between the two point clouds and publish the correction from the `map` frame to the `odom` frame.

`initialpose` remains the manual seed path. A `geometry_msgs/msg/TransformStamped` on `seed_topic` (default `/localization/map_to_odom_seed`) supplies an automated `map -> odom` initial guess. Seeds are never published as TF. The node starts broadcasting `map -> odom` only after an alignment was accepted (see the state machine below); rejected attempts never replace the published transform.

Without any prior map (`self_map.enabled`, launch argument `self_map:=true`, see "Self map mode") the map frame is the LIO odom frame at the start and the node builds a map of its own scans to find its place again after a LIO restart.

With a `map_bundle` (see "Global relocalization") the node can also find its pose without any seed: after a LIO restart or kidnapping, at a cold start away from the spawn point, or on demand with the `~/relocalize` service. Without `map_bundle` everything below behaves as before.

Initial guess priority: pending seed (`/initialpose`, `seed_topic`, spawn prior, or the internal LIO restart seed), then the state's own guess (INITIALIZING: `init_pose`; NORMAL / OBS_DEGRADED: the estimator pose; SUSPECT: the last trusted `map -> odom`; LOST: none, the registration is skipped). An operator, supervisor or spawn prior seed replaces a pending internal restart seed; the internal seed never replaces one of those. The continuity limits (`max_registration_translation_correction` / `max_registration_yaw_correction`) are measured against the chosen guess for seeds, the `init_pose` alignment and recoveries, so a seed far from the previous result is accepted if the registration lands near the seed. A seed is retried on later scans until a registration with it is accepted, or `seed_max_attempts` (default 5) registrations with it were rejected, then it is dropped. Cycles that never reach GICP (no cloud, missing `odom -> base_link` TF) do not use up attempts. With `constrain_to_ground`, a missing TF drops that scan, logs a throttled warning and publishes `false` on the status topic (if `publish_status`).

`map -> odom` is broadcast at 20 Hz, stamped with the node clock (`now()`, sim-time aware), not the last scan time.

## Localization state machine

The node estimates the planar part (x, y, yaw) of `map -> odom` with a small Kalman filter and watches the LIO's `odom -> base_link`. Each 2 Hz registration cycle yields an observation (GICP result plus the observable subspace of its Hessian). The 20 Hz timer samples `odom -> base_link` and feeds the LIO watchdog (restart, velocity fault, divergence, stale). Everything is mutated under `state_mutex_`; GICP runs outside the lock and its result is dropped if the LIO state changed meanwhile.

| State | Meaning | Registration guess | Published `map -> odom` |
| --- | --- | --- | --- |
| `INITIALIZING` | no trusted pose yet | pending seed, else `init_pose` | nothing |
| `NORMAL` | observations agree with the estimate | estimator pose | estimator pose |
| `OBS_DEGRADED` | observation weak, rejected or mismatching, LIO carries on | estimator pose | estimator pose |
| `SUSPECT` | `map -> odom` doubted, recovery attempts | last trusted `map -> odom` | last trusted `map -> odom` (held) |
| `LOST` | `map -> odom` invalid | pending seed only (none: registration skipped; with a `map_bundle` the automatic search runs: first restricted around the last trusted `map -> base`, the whole map later, see "Triggers") | last trusted `map -> base` frozen: `map_base * odom_base^-1` |

Transitions (full table in `localization_state_machine.hpp`):

- `INITIALIZING` -> `NORMAL`: seed accepted, or the `init_pose` alignment is accepted. An alignment is accepted when the quality gates pass (inliers, mean error, finite, planarity), the observation has full rank (x, y and yaw all observable) and the result is within the correction limits of the guess.
- `NORMAL` <-> `OBS_DEGRADED`: a passing observation (quality ok, informative, innovation gate passed) updates the filter; a weak one (bad quality, or no observable direction) gives `OBS_DEGRADED` without changing the estimate. Only a **full-rank** passing observation (x, y and yaw all observable) gives `NORMAL` and resets the conflict counter. A rank-deficient passing one (corridor, a single wall) still updates the observable directions of the filter, but it is weak evidence: it neither counts nor resets the conflict counter, does not promote `OBS_DEGRADED` to `NORMAL`, and does not demote `NORMAL`. (Field case: after a wrong pose was adopted, every ~3 s a rank-1 observation with `mean_error` 0.45 (just under the 0.5 gate) passed and kept resetting the counter, which delayed the escalation to `SUSPECT` by 10 s.)
- `NORMAL` / `OBS_DEGRADED` -> `SUSPECT`: `conflicts_before_suspect` consecutive innovation conflicts (good, informative observation that fails the NIS / physical limits gate) or registration mismatches, or a LIO velocity fault. A mismatch is a finite, planar registration with `inliers >= min_registration_inliers` (plenty of support) whose `mean_error > max_registration_mean_error`, with rank > 0: a grossly wrong pose that is well supported (e.g. the robot was moved while LIO stayed put). It counts exactly like a conflict (reason `persistent registration mismatch`) and never updates the estimator. Rejections for too few inliers, non-finite, non-planar or rank 0 stay weak and never escalate (an empty corridor or cave with sparse points must not lose the map). Weak and rank-deficient passing observations neither count nor reset; only a full-rank passing one resets the counter.
- `SUSPECT` -> `NORMAL`: a registration from the last trusted `map -> odom` is accepted (full rank, within the correction limits). `suspect_failures_before_lost` (6) failures -> `LOST`; a failed `SUSPECT` search counts as one, like a failed registration (field kidnap of 5.2 m: 3 failures took `SUSPECT` to `LOST` in about 1.5 s, before the local search had a real chance).
- any trusted state or `SUSPECT` -> `LOST`: LIO restart (`odom -> base_link` jumped back to the origin, or reset to exact identity; the watchdog is fed with the node clock, so a backwards LIO stamp is not seen) or LIO divergence (non-finite pose).
- `LOST` -> `NORMAL`: an accepted seed. After a LIO restart the node queues an internal recovery seed `last_trusted_map_base * new_odom_base^-1`; a rejected recovery seed is dropped after `seed_max_attempts` and then the global search takes over (with a `map_bundle`) or the node waits for `/initialpose` or the seed topic.
- any state: an accepted seed gives `NORMAL` (an operator `/initialpose` far from the estimate is a seed, not an observation).
- with a `map_bundle`, the global search triggers of the next table; an accepted search result is a seed-equivalent re-initialization (`NORMAL`).

A stale `odom -> base_link` (no new sample for `lio_health.stale_timeout_s`) is reported as ` [lio stale]` on the state topic and does not change the state.

Every transition is logged at INFO with its reason.

### Topics

| Topic (parameter) | Type | Content |
| --- | --- | --- |
| `/localization/pose_trusted` (`pose_trusted_topic`) | `std_msgs/Bool`, transient_local | `true` in `NORMAL` / `OBS_DEGRADED`; on change and at 1 Hz |
| `/localization/state` (`state_topic`) | `std_msgs/String` | `"<STATE>: <reason>"` (plus ` [lio stale]`); on transition and at 1 Hz |
| `/localization/reloc_status` (`status_topic`, only with `publish_status`) | `std_msgs/Bool` | per registration cycle: `true` when the result was accepted |

### Parameters

Parameters added or changed over time (all have defaults; see `config/hero_normalized.yaml` for comments):

| Parameter | Default | Meaning |
| --- | --- | --- |
| `seed_max_attempts` | 5 | rejected registrations before a pending seed is dropped |
| `max_ground_height_error` / `max_ground_tilt_rad` | 0.05 m / 0.0873 rad | planarity gates for `constrain_to_ground` |
| `spawn_prior.{enabled,side,red,blue}` | false, `red`, zeros | `[x, y, yaw]` in the map frame, queued once as the initial seed (TODO: fill measured coordinates) |
| `pose_trusted_topic`, `state_topic` | `/localization/pose_trusted`, `/localization/state` | state outputs |
| `observability.information_scale` | 0.1 | scale of the GICP Hessian information (calibrate on a bag) |
| `observability.min_sigma_xy`, `min_sigma_yaw` | 0.02 m, 0.005 rad | noise floor of the observation covariance |
| `observability.max_sigma_xy`, `max_sigma_yaw` | 50 m, 3.14 rad | weak prior for unobserved directions |
| `observability.translation_information_threshold`, `yaw_information_threshold` | 100 | information needed to call a direction observable |
| `observability.restrict_dof_weight` | 1e9 | weight of `RestrictDoFFactor` that is undone |
| `estimator.q_xy_per_m`, `q_xy_per_s` | 1e-4, 1e-6 | x/y covariance growth per LIO metre / second |
| `estimator.q_yaw_per_rad`, `q_yaw_per_m`, `q_yaw_per_s` | 1e-4, 1e-6, 1e-8 | yaw covariance growth |
| `estimator.nis_tail_probability` | 1e-3 | false rejection rate of the NIS gate |
| `estimator.max_correction_translation_m`, `max_correction_yaw_rad` | 1.5 m, 15 deg | physical limit of one correction |
| `state_machine.conflicts_before_suspect` | 7 | consecutive conflicts -> `SUSPECT` |
| `state_machine.suspect_failures_before_lost` | 6 (was 3) | failed recoveries -> `LOST` |
| `lio_health.max_linear_speed`, `max_yaw_rate` | 6 m/s, 20 rad/s | velocity fault limits |
| `lio_health.velocity_window_s`, `velocity_min_span_s`, `velocity_confirm_samples` | 0.3, 0.05, 2 | velocity fault window and confirmation |
| `lio_health.restart_origin_radius`, `restart_min_prev_distance` | 0.3 m, 1.0 m | restart: lands near the origin after being far |
| `lio_health.time_backwards_tolerance_s`, `identity_epsilon`, `identity_reset_min_prev` | 1e-3, 1e-9, 0.01 | other restart signatures |
| `lio_health.stale_timeout_s` | 1.0 | no `odom -> base_link` sample for this long is stale |

Limitations: the LIO watchdog needs `robot_base_frame` (without it no `odom -> base_link` is watched); `LOST` without a seed and without a `map_bundle` waits for `/initialpose` or the seed topic; the covariance model (`information_scale`, process noise) is a conservative first guess that needs calibration against a bag.

## Global relocalization

Scan Context candidates from a prebuilt map bundle, verified by the same 3-DoF GICP as the tracking. Enabled by the `map_bundle` parameter (launch argument `map_bundle:=/path/to/bundle`); empty (default) disables everything in this section.

### Workflow

1. Build the prior PCD with the LIO (gravity aligned, in the map frame, the same file as `prior_pcd_file`). For a raw LIO map saved on site use `prepare_map` (see "On-site mapping"), which also levels and cleans the map and builds the bundle in one step.
2. Build the bundle offline:

   ```zsh
   ros2 run small_gicp_relocalization build_map_bundle \
     --input prior_map.pcd --output /path/to/bundle \
     --step 0.5 --clearance-radius 0.3 --max-radius 15 --num-rings 30
   ```

3. Launch with the bundle:

   ```zsh
   ros2 launch small_gicp_relocalization hero_small_gicp.launch.py \
     prior_pcd:=prior_map.pcd map_bundle:=/path/to/bundle
   # or through the bringup: ... relocalization:=small_gicp prior_map:=prior_map.pcd map_bundle:=/path/to/bundle
   ```

`prior_pcd_file` stays the registration target. The bundle's keyframes and `prior_pcd_file` must be in the same map frame: build the bundle from the cloud as it is registered (so `map_to_prior_pcd` should be the identity, the node warns otherwise). If `prior_pcd_file` is empty the bundle's `map.pcd` is the target. A bundle that cannot be loaded (missing files, bad values) or a missing `robot_base_frame` stops the node at startup with an error naming `map_bundle`.

### Triggers

A search starts only when no seed is pending (seeds are the cheap path and go first) and the scan buffer is full (`query_accumulation_s`).

| State | Trigger | Search |
| --- | --- | --- |
| `LOST` (restricted) | no pending seed and a last trusted `map -> base` is known; repeated every `retry_period_s` while `LOST`. Runs first in every `LOST` episode, and again while it ended with `ambiguous` | only candidates within `lost_radius` (8 m) of the last trusted `map -> base`, no yaw prior; the refined pose must lie inside that radius (pose prior gate, as in `SUSPECT` local). Status `searching (lost restricted (r=8.0 m))`, result `lost restricted (r=8.0 m): ...` |
| `LOST` (unrestricted) | no pending seed; the restricted search ended without a pose and NOT ambiguous, and `LOST` lasted `lost_unrestricted_after_s` (5 s); or no last trusted pose exists (never trusted: at once) | whole map, no prior (the previous `LOST` behaviour, with the 1.5 `ambiguity_ratio`). Status `searching (lost unrestricted)`, result `lost unrestricted: ...` |
| `INITIALIZING` | no seed and no accepted `init_pose` alignment after `init_timeout_s`, or `require_seed_for_initial_alignment` with no seed (immediately) | whole map, no prior |
| `INITIALIZING` with `spawn_prior.enabled` | the spawn seed was dropped (`seed_max_attempts` rejections) | only candidates within `spawn_prior_radius` of the spawn point and its yaw (`spawn_prior_yaw_sigma`); no fallback: with a wrong spawn point the node stays `INITIALIZING` instead of jumping somewhere, `~/relocalize` searches the whole map |
| `SUSPECT` | the recovery from the last trusted `map -> odom` failed once (the cheap attempt goes first) | local candidates within `suspect_radius` of the last trusted `map -> base` (yaw, `suspect_yaw_sigma`) plus `suspect_global_fallback_candidates` unrestricted ones; a failed search counts as a failed recovery |
| any | `ros2 service call /small_gicp_relocalization/relocalize std_srvs/srv/Trigger` | whole map, no prior, ignores pending seeds and the `LOST` order above (an explicit unrestricted search) |

### Search

- Query scan: the registered clouds of the last `query_accumulation_s` (they are in `odom`, so their union is exact), reduced to the highest point per `query_voxel_size` voxel, in the gravity aligned base frame of the newest scan: `p_q = Rz(-yaw_ob) * (p_odom - t_ob)` in x / y and `z = p_odom.z - t_ob.z + h`, the height above the floor (see "Vertical reference" below; `h` is the height of `base_link` above the bundle floor). `(t_ob, yaw_ob)` is `odom -> base_link` at the newest scan. The buffer is cleared on a LIO restart or fault.
- Candidates: `ScanContextParams` of the bundle; a pool of `8 * top_k` descriptors is thinned to `top_k` distinct places (`candidate_nms_radius`), so the neighbours of one place cannot hide a second one.
- Verification: for each candidate, the descriptor yaw first, `map -> base = (candidate.xy, yaw)` at `map_ground_z`, converted to `map -> odom` with the reference `odom -> base`, then the 3-DoF GICP of the tracking (same gates, observability, correction limits, plus `min_inlier_ratio` of the query points). Pass 1 runs the descriptor yaw of every candidate, pass 2 the `sweep_count` sweep yaws candidate by candidate. Capped by `max_hypotheses` and `max_time_s`. The best hypothesis is the one with the lowest mean error that passes the gates with full rank. The best must also have `mean_error <= global_reloc.max_accept_mean_error` (see below), else the search fails. The sweep stops early when the best has `mean_error < early_accept_mean_error` (default `0.6 * max_registration_mean_error`) and at least twice `min_registration_inliers`; the descriptor yaw of every candidate is still run, since the ambiguity check needs the other places.
- Ambiguity: if a second hypothesis whose pose differs by more than 1 m or 20 deg has a mean error within `ambiguity_ratio` (1.5) of the best, the whole search is rejected (both poses are logged). This is what protects a symmetric arena: the twin place fits about as well as the true one. Field evidence for 1.5 (was 1.1): on the point symmetric RMUL map with real LIO scans the twin fit at 0.1798 and the true pose at about 0.24, a ratio of 1.33, so 1.1 accepted the twin (earlier twin pairs were 1.004 and 1.05): `mean_error` cannot rank a place against its twin within 10 % on this map pair. A rival 1.5x worse or more is not a rival. Rivals are all hypotheses that pass the quality gates, also rank-deficient ones (they cannot win, but a weak Hessian at the true place must not let a wrong full-rank place win unopposed).
- Acceptance limit: `global_reloc.max_accept_mean_error` (default 0.35) applies to the winning hypothesis of every search (global, `SUSPECT` local, spawn prior, `~/relocalize`), in addition to the quality gates, full rank, `min_inlier_ratio` and the ambiguity check. A search adopts a pose out of nothing, so it has to be stricter than tracking, which only confirms an estimate that is already trusted (gate `max_registration_mean_error`, 0.5): in the field a wrong place was accepted at 0.481 while the true pose fits at 0.23 - 0.25. 0.35 sits clearly below the tracking gate and above the steady state error of the RMUL prior map. The value depends on the map and the sensor and must be calibrated per map: take the `mean_error` that `GICP accepted` logs while tracking on the true pose and set the limit about 1.4x above it, below `max_registration_mean_error` (the node warns at startup when it is above; the effective limit is then `max_registration_mean_error`). A search whose best is above it fails (log: best pose, its error and the limit) and counts as a failed recovery in `SUSPECT`; the early exit never waits for more than the limit.
- Pose prior gate: a prior-restricted search (spawn prior; `SUSPECT` local with `suspect_global_fallback_candidates: 0`; `LOST` restricted, which has no yaw prior, so only the radius) also requires the REFINED pose of a hypothesis to lie inside the prior: within `radius` of its centre and within `max(yaw_gate_sigmas * yaw_sigma, 2 sectors)` of its yaw. The candidate filter only gates the descriptor yaw seed; the sweep yaws and GICP can end anywhere. A hypothesis outside the prior can neither win nor rival (the prior is what tells the twin pose of a symmetric arena apart). Field case: the `SUSPECT` search adopted `(0.35, -3.03, -110.7 deg)` with a prior of `0 deg +- 86 deg`. Unrestricted searches (`LOST` unrestricted, `~/relocalize`, `INITIALIZING` without spawn prior) have no prior and are not gated.
- Candidate diagnostics: every search logs one INFO line `Global candidates (mode): N in the pool, M distinct places, descriptor distance a..b (distance_threshold t, yaw gate s sigma)`, and the accepted message ends with `candidates=M`. In the field case the verified list was short (about 5 places, 32 hypotheses, no early exit) and did not contain the true place; the most likely reason is the `distance_threshold` 0.8 cut: the Scan Context distances of this map are high even for the true place (the true place scored 0.774, the wrong accepted one 0.720; a noise-free virtual scan from the exact true pose scores a median of 0.52 and a 90th percentile of 0.72 at its own place), so a real scan easily lands the true place just above the threshold and it is never verified (the log of that run did not record the candidate list, so this is not proven). If the line shows the distances close to the threshold, raise `distance_threshold` for the map.
- Result: accepted means `estimator.initialize` with the observability covariance and `NORMAL` (log `global relocalization accepted: candidate kf=.. dist=.. yaw=.. mean_error=.. hypotheses=.. time=..`). A failed search leaves `LOST` / `INITIALIZING` as they are and retries after `retry_period_s`; in `SUSPECT` it counts as a failed recovery. The state topic carries the status: `"<STATE>: <reason> [global: searching]"`, `[global: ambiguous: ...]`, `[global: no candidate verified ...]`; the automatic `LOST` searches name the mode that ran: `[global: searching (lost restricted (r=8.0 m))]`, `[global: lost restricted (r=8.0 m): ambiguous: ...]`, `[global: lost unrestricted: ...]`. The accepted message ends with `mode=lost, restricted` / `lost, unrestricted` / `global` / ... . When a `SUSPECT` search ends with no candidate verified, an INFO line states the radius (`SUSPECT local search: no candidate verified within 5.0 m of the last trusted pose (global_reloc.suspect_radius)`), so a kidnap farther than the radius is recognisable; the `LOST` searches then cover `lost_radius`.

### Threading

The node runs in a single threaded executor (component container), so the search runs on a dedicated worker thread with a job queue of size 1: the 20 Hz TF timer, the LIO sampling and the 2 Hz registration never wait for it. The executor thread (a 10 Hz timer) builds the job from the scan buffer, hands it over, and applies the result under `state_mutex_`. The worker only reads immutable data (bundle, target cloud and KD-tree, parameters) and has its own GICP registration object; it takes no node lock. A result is discarded when the LIO epoch changed, a new seed arrived, another result was adopted, or the state left the one the search started in (an automatic search from `SUSPECT` may end in `LOST`; `~/relocalize` results are not tied to a state). The registration timer still runs its own GICP on the executor thread, as before.

### Topics, services, parameters

| Name | Type | Content |
| --- | --- | --- |
| `~/relocalize` | `std_srvs/srv/Trigger` | requests a whole-map search; `success: false` without a `map_bundle` (self map mode: until the self map has `self_map.min_keyframes_for_search` keyframes) |
| `/localization/state` | `std_msgs/String` | now with `[global: ...]` while a search runs / after a failed one |
| `map_bundle` | string | bundle directory, empty disables the global search |
| `global_reloc.query_accumulation_s`, `query_voxel_size`, `min_query_points` | 1.0 s, 0.2 m, 200 | query scan |
| `global_reloc.retry_period_s`, `init_timeout_s` | 2.0 s, 3.0 s | triggers |
| `global_reloc.spawn_prior_radius`, `spawn_prior_yaw_sigma` | 3.0 m, 0.3 rad | spawn prior as `PositionPrior` |
| `global_reloc.suspect_radius`, `suspect_yaw_sigma`, `suspect_global_fallback_candidates` | 5.0 m, 0.5 rad, 0 (local only: global candidates bring back the twin pose of a point-symmetric arena) | `SUSPECT` search |
| `global_reloc.top_k`, `distance_threshold`, `yaw_gate_sigmas`, `candidate_nms_radius` | 15, 0.8, 3.0, 1.5 m | `SearchParams` and place thinning |
| `global_reloc.min_inlier_ratio` | 0.7 | share of the query points with a correspondence |
| `global_reloc.sweep_count`, `max_hypotheses`, `max_time_s` | 6, 60, 3.0 s | verification effort |
| `global_reloc.lost_radius` | 8.0 m | `LOST`: radius of the restricted search around the last trusted `map -> base` (no yaw prior); must be > 0 and finite |
| `global_reloc.lost_unrestricted_after_s` | 5.0 s | `LOST`: unrestricted (whole map) search only after this much `LOST` time and a non-ambiguous restricted failure; >= 0 and finite. Never trusted: at once |
| `global_reloc.early_accept_mean_error`, `ambiguity_ratio` | 0 (= 0.6 * `max_registration_mean_error`), 1.5 (was 1.1) | early exit and ambiguity (>= 1) |
| `global_reloc.max_accept_mean_error` | 0.35 | mean error limit of the winning hypothesis of every search; must be > 0 and finite, stricter than `max_registration_mean_error`; calibrate per map (about 1.4x the steady state tracking error) |
| `global_reloc.num_threads` | 2 | GICP threads of the worker |

### Symmetric arenas

The RMUL arena is point symmetric: a pose and its twin `(W, H) - p` with yaw + 180 deg see the same scan, and with real scans their `mean_error` differs by far less than the noise. Policy: when the arena cannot tell places apart, refuse and stay `LOST` / untrusted instead of silently choosing.

- `LOST` leans on the last trusted pose first (`lost_radius`): the twin is excluded when it is farther than the radius from that pose, then the nearer place is chosen. With both inside the radius the search is ambiguous and refused, and an ambiguous restricted answer never escalates to the whole-map search (it would only be more ambiguous); it is retried every `retry_period_s`.
- Field case (RMUL sim, real scans, prior bundle): kidnapped 5.2 m, last trusted `map -> base` about `(3.8, 0.6)`, truth `(0.0, -3.0)`, twin about `(-0.4, -1.6, yaw + 180 deg)`, which is 4.8 m from the last trusted pose, nearer than the truth. The `SUSPECT` search (5 m) found 2 candidate places and verified none, 3 failures took it to `LOST` in about 1.5 s, and the old unrestricted `LOST` search accepted the twin at `mean_error` 0.1798 (the true pose 0.24, a ratio of 1.33, so the 1.1 ambiguity check did not fire) while `pose_trusted` stayed true and the node was wrong by 6.4 m. Now: 6 failures before `LOST`, ratio 1.5, and in this geometry the `LOST` search has the truth (5.2 m) and the twin (4.8 m) inside 8 m with errors 1.33x apart, so it is expected to be refused with `pose_trusted` false (checked in the node tests with equal errors and in the unit test with the field numbers, not replayed on the field data). Proximity cannot pick the truth here (the twin is nearer); the operator gives `/initialpose` (a UWB `gate` input would resolve it, see `docs/CHANGELOG.md`).
- To prefer the nearer place on a map where the robot is only ever carried a short way, set `lost_radius` below the twin distance of the last trusted pose (the node tests do that); the cost is that a kidnap farther than the radius is only searched by the unrestricted search, which is ambiguous in a symmetric arena.

Limitations: the thresholds (`min_inlier_ratio`, `ambiguity_ratio`, `distance_threshold`, the early exit) are untested on real scans (`ambiguity_ratio` 1.5 rests on one field pair, 1.33); the ambiguity test compares mean errors, which do not see the share of unexplained points; the bundle's virtual scans model neither lidar blind zones nor dynamic objects; a bundle that does not match the map in use yields candidates that fail verification (no pose), never a wrong pose by itself; `map_to_prior_pcd` is not applied to the bundle.

## Global relocalization building blocks (Phase 2A)

Pure C++ pieces (no rclcpp) plus an offline tool for the Scan Context based global search above. `global_reloc.hpp` adds the query frame transform (`buildQueryPoints`), place thinning (`suppressNearbyCandidates`) and the hypothesis verification logic (`verifyCandidates`, evaluator injected) on top of them.

| Header | Content |
| --- | --- |
| `scan_context.hpp` | `ScanContextParams`, `makeScanContext`, `ringKey` / `sectorKey`, `scanContextDistance` (coarse sector-key alignment + fine search) / `scanContextDistanceFull`, `yawFromShift`, `blurRings` |
| `map_bundle.hpp` | `MapBundle`, `loadMapBundle`, `saveMapBundle`, `validateMapBundle`, `augmentOffset` |
| `descriptor_search.hpp` | `PositionPrior`, `Candidate`, `SearchParams`, `searchCandidates`, `searchLocalThenGlobal`, `yawHypotheses` |
| `self_map.hpp` | `SelfMapBuilder`, `SelfMapParams`, `SelfMapSnapshot` (Phase 3B, see "Self map") |
| `gicp_target.hpp` | `GicpTarget` (sampled cloud with covariances + KD-tree, immutable), `buildGicpTarget()`: the prior map load and every self map rebuild (links small_gicp / PCL, not pure) |
| `bundle_builder.hpp` | `generateBundleFromCloud`, `generateVirtualScan`, `ScanCloud`, voxel filters, `estimateGroundZ` |

### Conventions

- Descriptor input: points relative to the robot, `x` / `y` planar offset, `z` height above the floor. The yaw of the point frame is arbitrary, the frame must be gravity aligned. The node builds the query relative to `base_link`, which is not necessarily on the floor, and adds the height of `base_link` above the floor (see "Vertical reference").
- Polar cells: azimuth `atan2(y, x)` in `[0, 2*pi)`, counter-clockwise, `num_sectors` sectors; `num_rings` linear rings up to `max_radius`. A cell holds the maximum height of its points, 0 means empty. Points below `min_height` (floor) or above `max_height` are ignored.
- Distance: mean over the columns of `1 - cos` (columns empty in both descriptors are skipped, a column empty in only one counts 1), minimum over the column shifts, after `blurRings(., ring_blur)` along the rings so a feature that moves to the next ring is a partial instead of a total mismatch. The shift is first aligned with the sector keys, then searched over `+-ceil(search_ratio * num_sectors)` sectors.
- Yaw sign (the important one): the candidate is the descriptor of a yaw-0 map-frame virtual scan, the query is the descriptor of the robot-frame scan. `shift` means query column `j` matches candidate column `(j + shift) mod num_sectors`, and `yawFromShift(shift) = shift * 2*pi / num_sectors` (wrapped) is then the robot yaw in the map frame, so `Candidate::yaw_seed` can seed the registration directly. Rotating a cloud by `+theta` gives `-theta`. The resolution is one sector (4 deg by default).

### Bundle format

`build_map_bundle` writes a directory:

| File | Content |
| --- | --- |
| `bundle.yaml` | flat `key: value` text: `version` (1), `num_rings`, `num_sectors`, `max_radius`, `min_height`, `max_height`, `search_ratio`, `ring_blur`, `ground_z`, `sensor_height`, `keyframe_count`, `augment_count`, `augment_offset`. All keys are required, unknown or duplicate keys are rejected. |
| `keyframes.txt` | one line per keyframe: `id x y z` (map frame, `z` = ground height, `z` optional when reading) |
| `descriptors.bin` | little-endian: magic `SCDB`, `uint32` version, `num_rings`, `num_sectors`, `keyframe_count`, `augment_count`, then `float32` data keyframe by keyframe, augment by augment, each descriptor column-major (`num_rings x num_sectors`) |
| `map.pcd` | the registration map (voxelized, original coordinates) |

`ground_z` is the height of the FLOOR in the map frame of `map.pcd` / `prior_pcd_file`. Descriptor heights are heights above that floor. Bundle format and version are unchanged by the vertical reference below, so bundles written by older builds stay loadable.

Each keyframe has `augment_count` descriptors: the centre and virtual scans from lateral map-frame offsets `augment_offset` (centre, `+x`, `-x`, `+y`, `-y`, then diagonals) to tolerate position error; `Candidate::xy` is the position of the best matching one. An augmented descriptor that is bit-identical to the centre one stands for an offset position that was not free, searches ignore it. `loadMapBundle` validates the version, keys, sizes, finite and non-negative values and that all files exist (`std::runtime_error` with a message).

### Vertical reference

A bundle descriptor stores heights above the floor: the builder shifts z so that `ground_z` (the floor, estimated or given) is 0. The query descriptor is built relative to `base_link` (`z = p_odom.z - t_ob.z`). `base_link` sits at `map_ground_z` in the map frame (the z `constrain_to_ground` enforces and candidate poses are placed at), so it is `h = map_ground_z - bundle.ground_z` above the floor. Field case: the RMUL prior has its floor at `ground_z = -0.059` with `base_link` at z = 0, so every query height was 6 cm too low against the bundle (more with a higher mounted `base_link`; the effect grows with `h` and decides which cells pass `min_height`).

Fix (node side, `baseHeightAboveGround()` in `global_reloc.hpp`): the node adds `h` to the query heights, `query_height_offset = map_ground_z - bundle.ground_z`, logged at startup (a WARN when `h` is below -0.05 m or above 0.5 m: wrong `map_ground_z` or a bundle from another map). Chosen over moving the zero of the builder to `map_ground_z` because the bundle stays a pure description of the map (independent of the robot and of node parameters), needs no format change, and old bundles keep working. If `base_link` really is on the floor (`map_ground_z == ground_z`) nothing changes. `map_ground_z` therefore has to be the true z of `base_link` in the prior map frame; after `prepare_map` that is 0 (the LIO origin is `base_link` at the start and leveling is about the origin).

### Tool

```zsh
ros2 run small_gicp_relocalization build_map_bundle \
  --input prior_map.pcd --output /path/to/bundle \
  [--ground-z Z] [--step 1.5] [--map-voxel 0.15] [--scan-voxel 0.4] \
  [--sensor-height 0.66] [--augment-offset 2.0 --augment-count 3] [--clearance-radius 0.4] \
  [--num-rings 40 --num-sectors 90 --max-radius 40 --min-height 0.15 --max-height 3.0] \
  [--search-ratio 0.1] [--ring-blur 0.25] [--overwrite]
```

The input must already be gravity aligned and leveled (`prepare_map` does that for a raw LIO map). Steps: voxel-downsample (`map-voxel`); ground height from `--ground-z` or, by default, the dominant peak of the z histogram within 1 m above the 1st percentile (printed); shift z so the ground is 0 in descriptor space (`ground_z` is recorded, `map.pcd` keeps the original coordinates); grid positions every `step` metres inside the map bounds; a position is kept only with ground support (at least 3 points within 0.1 m of the ground inside 0.6 m) and no point 0.1 to 0.8 m above ground within `clearance-radius`; for each kept position a virtual scan is taken from the highest point per `scan-voxel` voxel within `max-radius` and a yaw-0 descriptor is built, plus the augmented ones (offsets that are not free reuse the centre descriptor). A summary is printed (points, ground height, bounds, keyframes, descriptor time). The defaults suit a ~28 x 15 m arena; for a small map pass a smaller `--max-radius` (about the map diagonal) and `--step` (the tool prints a hint).

Visibility culling is an approximation: per 1 degree azimuth bin the points are processed by range and a point is dropped when a nearer point of that bin is seen under a higher elevation angle from `sensor_height` (so low boxes do not hide tall walls, tall obstacles hide everything behind them). Each point also occludes the neighbouring bins within its voxel half width, and only points nearer by more than `0.3 m + 10 %` of the range occlude, so surfaces seen at a grazing angle do not hide themselves. Surfaces are not reconstructed and real lidar effects (min range, beam gaps, dynamic objects) are not modelled.

### Search

`searchCandidates(bundle, query, {top_k = 15, distance_threshold = 0.8, yaw_gate_sigmas = 3}, prior)` is brute force over every keyframe and augmented descriptor (best augmented descriptor per keyframe), sorted by distance with ties broken by `keyframe_id`. A `PositionPrior {xy, radius, yaw?, yaw_sigma}` keeps only descriptors whose position is within `radius` of `xy`; if it has a yaw, descriptors whose `yaw_seed` differs from it by more than `max(yaw_gate_sigmas * yaw_sigma, 2 sectors)` are dropped (`yaw_gate_sigmas <= 0` disables this). `searchLocalThenGlobal` returns the prior-filtered candidates (tagged `kLocal`) followed by up to `global_fallback_candidates` (5) best unrestricted ones not already listed (`kGlobal`). `yawHypotheses(candidate, 6)` returns `yaw_seed` first, then `wrap(k * 2*pi / 6)` for `k = 0..5`, leaving out sweep angles within a quarter spacing of the seed.

## On-site mapping (Phase 3A)

When matches do not allow mapping beforehand, the team maps once during the adaptation session and gets a usable prior map and bundle within minutes with one command, no CloudCompare.

| File | Content |
| --- | --- |
| `map_preparation.hpp` | `estimateFloorPlane`, `levelingRotation`, `removeRadiusOutliers`, `prepareMap` (`PreparedMap`), `rollPitchYaw`; pure C++ / Eigen |
| `tools/prepare_map.cpp` | `prepare_map` executable (PCL / CLI wrapper) |
| `tools/bundle_cli.hpp` | argument parsing, bundle options, PCD I/O shared by `build_map_bundle` and `prepare_map` |
| `tools/onsite_map.sh` | installed as `onsite_map`: save_map service + wait for the file + `prepare_map` |

### Pipeline (`prepareMap`)

1. Finite filter, voxel downsample (centroid, `--voxel`, default 0.05 m) so the density is uniform.
2. Floor plane: the dominant low z peak of the histogram (`estimateGroundZ`) gives a band (+-0.5 m); seeded RANSAC (400 iterations, 5 cm inliers, only planes within 20 deg of horizontal) on that band, then least squares (total, eigen-decomposition) on all points within 5 cm, repeated until stable. Returns normal, offset, inliers, RMS, tilt. Fails with a clear message when fewer than 500 points / 5 % of the cloud are floor.
3. Tilt above `--max-tilt-deg` (default 10) is rejected: the LIO frame is gravity aligned (`fix_gravity_direction`), a big tilt means a bad map or a wrong surface picked as the floor.
4. Leveling: the minimal rotation that takes the floor normal to +z, about the map origin (the LIO start pose = `base_link` at the start), followed by a rotation about z that makes the yaw of the rotation zero. The origin and the heading of the start pose stay where they are (the plain minimal rotation would turn the heading by up to 0.4 deg at 10 deg tilt).
5. Field frame: `--start-pose X Y YAW` is where the mapping run started in the desired map frame; the transform is `T = Trans(x, y, 0) * Rz(yaw) * R_level`, so the LIO origin lands on the start pose. The PCD, the nav grid map, the spawn priors and the decision waypoints can then share one frame. Default `0 0 0` keeps the LIO start frame.
6. Z crop relative to the floor (`--z-min -0.3`, `--z-max 4.0`), then radius outlier removal on the voxelized cloud (voxel hash; at least `--outlier-min-neighbors` 3 points within `--outlier-radius` 0.3 m; thin walls with a few cm spacing survive, isolated points do not).

### `prepare_map`

```zsh
ros2 run small_gicp_relocalization prepare_map \
  --input raw.pcd --output DIR \
  [--start-pose X Y YAW_RAD] [--voxel 0.05] \
  [--outlier-radius 0.3 --outlier-min-neighbors 3] [--max-tilt-deg 10] \
  [--z-min -0.3 --z-max 4.0] [--overwrite] \
  [bundle options of build_map_bundle]
```

The bundle options are those of `build_map_bundle` with the arena tuned defaults `--step 0.5 --clearance-radius 0.3 --max-radius 15 --num-rings 30`, and `--ground-z` defaults to the fitted floor. Writes:

| Output | Content |
| --- | --- |
| `DIR/prior.pcd` | leveled, cleaned, aligned cloud: the tracking target (`prior_map`) |
| `DIR/bundle/` | bundle built from that cloud; its `map.pcd` (voxel `--map-voxel`, 0.15) is in the same frame |
| `DIR/prepare_report.yaml` | `transform` (xyz, rpy rad / deg, 4x4 matrix, raw -> prepared), `floor` (z, `base_link_height`, `tilt_corrected_deg`, raw normal, inliers, fraction, rms), `counts`, `bundle`, `timings_s`, all `params`, `launch_args` |

A non-empty `DIR` is refused without `--overwrite`, before any work. The summary ends with the exact launch arguments, `relocalization:=small_gicp prior_map:=DIR/prior.pcd map_bundle:=DIR/bundle`.

### `onsite_map`

```zsh
ros2 run small_gicp_relocalization onsite_map --output DIR [--start-pose X Y YAW] [prepare_map options]
```

Calls `/localization/save_map`, waits until the raw file is newer than the call and stops growing, runs `prepare_map` on it and prints the total elapsed time. The raw file is `${SENTRY27_LIO_OUTPUT_DIR:-$HOME/.ros/small_point_lio}/pcd/scan.pcd` (small_point_lio, the service writes it synchronously); super_lio writes `navigation/super_lio/super_lio/map/map.pcd` in the source tree (the path is compiled in, and the save happens asynchronously after the service answered): pass it with `--raw`. Other options: `--timeout S` (60), `--service NAME`, `--no-save` (use the existing file). A non-empty `DIR` is refused before the service is called.

Limitations: a single dominant plane is assumed (a map with a ramp or a platform bigger than the floor is not supported); the floor must be visible; the pipeline is only as good as the LIO map (drift over the lap is not corrected, close the loop by driving back to the start); dynamic objects (other robots) in the map are not removed beyond the outlier filter; super_lio has to be started with `lio.map.save_map: true`.

## Self map (Phase 3B)

A match may start with no prior map at all. The map frame is then the LIO odom frame at the start (`map->odom` = `init_pose` or the spawn prior pose, `base_link` on the ground at `map_ground_z`). If the LIO restarts or diverges later, the node needs a map to find its place again: a "self map" built on the fly from the robot's own scans, in the MAP frame. `self_map.hpp` holds the pure C++ building blocks (no rclcpp); "Self map mode" below is the node integration (Phase 3B-2).

### Self map mode

```zsh
ros2 launch hero2025_nav_bringup modes_launch.py mode:=hardware_smoke relocalization:=small_gicp self_map:=true
ros2 launch hero2025_nav_bringup sim_launch.py mode:=navigation relocalization:=small_gicp self_map:=true
ros2 launch small_gicp_relocalization hero_small_gicp.launch.py self_map:=true     # the node alone
```

No `prior_map` is needed (the launch validation: `small_gicp` requires `prior_map` unless `self_map` is true; `self_map:=true` with `prior_map` / `map_bundle` is an error, and so is `self_map:=true` with `relocalization:=none`). The node parameter is `self_map.enabled` (default false). It is exclusive with `prior_pcd_file` and `map_bundle`: the node refuses to start with both, naming the parameters, and it needs `robot_base_frame`.

**The map is the LIO's own.** A map built from the scans and poses of the same LIO session contains no information about its drift, so registering against it would only confirm the drift: tracking registration is OFF. The self map is used for one thing, finding the place again after a LIO restart or divergence. What the other modes get from a prior map (drift correction, a fixed map frame) is not available.

| State | In self map mode |
| --- | --- |
| `INITIALIZING` | Waits for the first `odom -> base_link` sample (nothing is published; no GICP). |
| `INITIALIZING` -> `NORMAL` | At that first sample: `map -> odom` = `init_pose` (grounded with `constrain_to_ground`), or with `spawn_prior.enabled` the spawn pose converted with the current `odom -> base_link` (the `/initialpose` path; the spawn prior is not queued as a seed). `estimator.initialize` with the prior covariance `diag(0.05 m, 0.05 m, 0.02 rad)^2` (the pose is known by definition), `pose_trusted` true, `map -> odom` published. Reason text: `self map mode: the map frame starts at the LIO odom frame (no prior map)`. |
| `NORMAL` / `OBS_DEGRADED` | The registration cycle runs no GICP and sends no observation; `OBS_DEGRADED` is unreachable and a weak scan changes nothing. `map -> odom` stays what it is (the start pose, or the pose the last recovery adopted). The cycle maps (below). |
| `SUSPECT` | Only from a LIO velocity fault. The existing recovery: GICP from the last trusted `map -> odom` against the current self map, then the local search of "Global relocalization" (from `min_keyframes_for_search` keyframes). No scan is added. |
| `LOST` | LIO restart, divergence, or failed recoveries. After a restart the internal seed (last trusted `map -> base`) is registered against the CURRENT self map with the strict limit (`min(global_reloc.max_accept_mean_error, max_registration_mean_error)`). If the robot was moved the seed is rejected (`seed_max_attempts`) and the whole-map search runs against the self map (ambiguity check, `min_inlier_ratio`, acceptance limit unchanged). An accepted result is the usual path: `estimator.initialize`, `onSeedAccepted`, new `map -> odom`. No scan is added. |

**Mapping** (registration timer, 2 Hz): the accumulated registered cloud (odom frame) is moved to the map frame with the current `map -> odom`, `map -> base = map -> odom * odom -> base` (the pose at the newest scan, else the latest sample), and `SelfMapBuilder::addScan(Pose2, points_map, map_base_z)` is called. A cycle is mapped only in trusted time: state `NORMAL`, no pending seed, no LIO velocity fault, a live `odom -> base_link`, and no `lio_epoch` / adoption change since the previous cycle (a cycle that may hold scans of two odom frames is skipped). Scans added after a recovery use the new `map -> odom`, so the map stays in one frame. The state text carries `[self map: kf=N pts=M]` (1 Hz and on transitions); the keyframe / point counts are also logged at INFO every 5 s.

**Search readiness.** The searches (`LOST`, the `SUSPECT` local search, `~/relocalize`) are possible once the installed map has `self_map.min_keyframes_for_search` (3) keyframes. Before that, `LOST` stays `LOST` (the pose is frozen at the last trusted `map -> base`, `map -> odom` keeps publishing), the state text shows `[global: self map too small (N of 3 keyframes installed)]`, a WARN is logged, and `~/relocalize` answers `success: false` with the same message. An operator `/initialpose` still works: it is verified by GICP against whatever the map covers (it cannot be verified where nothing was mapped).

**Threading and swap.** The registration target (`GicpTarget`: sampled cloud with covariances plus its KD-tree) and the bundle are immutable objects held as `shared_ptr<const>` and swapped as a pair under `map_mutex_` (`currentMap()` / `installMap()`). A consumer copies the pair once at the start of a run: `performRegistration` before its GICP, `launchGlobalSearch` into the job (the worker reads only the job's copy), so a swap in the middle changes nothing for it. A null target means "no GICP possible yet": the cycle is skipped with a throttled warning and `false` on the status topic, nothing else. The prior-map mode builds its target once at startup through the same function (`buildGicpTarget()`); an empty or degenerate prior map now stops the node at startup.

The builder lives on the executor thread (guarded by `state_mutex_` with the other state). A dedicated background thread (single flight, not the executor and not the search worker) rebuilds the target and the bundle: when the builder version changed and `self_map.refresh_period_s` (3.0 s) passed since the last hand-over, the executor takes `snapshot()` and hands over that immutable snapshot; the thread does the voxel sampling, covariances and KD-tree (`global_leaf_size`, `num_neighbors`, `global_reloc.num_threads`) like the prior-map load, swaps the pair (the bundle aliases the snapshot, no copy), and sets `global_enabled_` after the swap once the map has enough keyframes. The first keyframe is handed over at once. Measured with a rebuild every 0.1 s while driving, the 20 Hz `map -> odom` kept its stamps (max gap 0.055 s).

**Parameters** (`config/hero_normalized.yaml`, all validated at startup, also while the mode is off):

| Parameter | Default | Meaning |
| --- | --- | --- |
| `self_map.enabled` | false | the mode switch (launch: `self_map:=true`) |
| `self_map.refresh_period_s` | 3.0 s | rebuild of target + bundle at most this often, and only if the builder changed |
| `self_map.min_keyframes_for_search` | 3 | keyframes of the installed map for any search; must be <= `max_keyframes` |
| `self_map.keyframe_distance_m`, `keyframe_yaw_rad` | 1.0 m, 0.52 rad | keyframe criterion (`SelfMapParams`) |
| `self_map.min_keyframe_points`, `max_keyframes` | 300, 600 | keyframe acceptance and cap |
| `self_map.map_voxel_m`, `max_map_points` | 0.15 m, 200000 | merged map |
| `self_map.query_voxel_m` | 0.2 m | descriptor voxel (like `global_reloc.query_voxel_size`) |
| `self_map.scan_context.{num_rings,num_sectors,max_radius}` | 30, 90, 15 m | the defaults of `build_map_bundle` / `prepare_map`; the other descriptor values keep the `SelfMapParams` defaults |

`height_offset` is 0 and `ground_z` is `map_ground_z` (the descriptors and the query are both relative to `base_link`, which is on the ground). `init_pose`, `spawn_prior.*`, `map_ground_z`, `constrain_to_ground`, the `global_reloc.*` limits and `lio_health.*` apply as in the other modes.

**Limits.**

- No drift correction, by construction (see above). The map is only as good as the LIO poses it is fed.
- The map is built from trusted `NORMAL` time only, but nothing checks the LIO inside `NORMAL`: scans of a LIO that drifts slowly go into the map and thicken the walls (the `lio_health` events stop the mapping only when they fire).
- Without priors a symmetric arena (RMUL is point-symmetric) makes the whole-map search ambiguous: `LOST` then searches around the last trusted pose first (`global_reloc.lost_radius`, see "Symmetric arenas"); with the twin inside that radius it is refused and waits for an operator `/initialpose`. The internal restart seed has no ambiguity check, only the strict mean error limit: a wrong place that fits locally is accepted if the limit is not tight enough. In the synthetic room used by the node tests a restart seed 5.5 m and 180 deg off the truth was accepted at `mean_error` 0.011 (the true pose: 0.001 - 0.004) with the limits of the kidnap tests; the self map tests use 0.006. Calibrate `global_reloc.max_accept_mean_error` as for a prior map.
- The map contains only what was driven (and only 1 m apart): a restart in a corner never seen cannot be verified, and the search is weaker off the driven path than with a prior bundle (see "Measured"). The map is up to `refresh_period_s` + one rebuild old.
- A restart while the map is below `min_keyframes_for_search` keyframes, or before the first rebuild, is not recoverable automatically (see "Search readiness").
- Dynamic objects are mapped as walls; the map is never pruned (it stops at `max_keyframes` / `max_map_points`).

### Building blocks (`self_map.hpp`)

```cpp
SelfMapBuilder builder(SelfMapParams{});            // throws std::invalid_argument on bad params
bool added = builder.addScan(map_to_base, points_map, base_z);
std::shared_ptr<const SelfMapSnapshot> snap = builder.snapshot();
// snap->bundle      MapBundle for searchCandidates / searchLocalThenGlobal
// snap->map_points  voxel centroids, registration target
// snap->version     bumps with every added keyframe
builder.reset(); builder.keyframeCount(); builder.pointCount(); builder.version(); builder.stats();
```

`SelfMapBuilder` is not thread-safe: the owner serializes all calls (the snapshot, once taken, is immutable and may be used from any thread).

### `addScan(map_to_base, points_map, base_z)`

- `points_map`: the registered scan already in the MAP frame (world points, z in the map frame). `map_to_base`: robot pose in the map frame. `base_z`: map z of `base_link`.
- A scan becomes a keyframe if it is the first one, or the robot moved at least `keyframe_distance_m` or turned at least `keyframe_yaw_rad` since the last KEYFRAME (not the last scan). A candidate whose query cloud has fewer than `min_keyframe_points` points is rejected and does not count as the last keyframe. No keyframes are added after `max_keyframes` (the map stops growing; the match lasts a few minutes).
- For a keyframe: all scan points are merged into the global voxel map (centroid of all points that fell into a voxel, one point per voxel), and one Scan Context descriptor is stored. The descriptor is built with `buildQueryPoints` (same math as the node's query: heights `z - base_z + height_offset`, highest point per `query_voxel_m` voxel, planar range `scan_context.max_radius`) but with heading 0: bundle descriptors are yaw-0 map-frame scans (see "Conventions"), so `Candidate::yaw_seed` of a later query is the robot yaw in the map frame. Descriptors are real scans, `augment_count` is 1 (no virtual augmentation).
- Returns `true` if a keyframe was added, `false` otherwise (`SelfMapStats` tells why: not a keyframe, too few points, `max_keyframes` reached, non-finite pose).
- Map size is bounded: when `max_map_points` voxels exist no new voxel is created (existing voxels keep refining their centroid) and each refused voxel is counted in `dropped_voxels`.

### Parameters (`SelfMapParams`)

| Parameter | Default | Meaning |
| --- | --- | --- |
| `keyframe_distance_m` | 1.0 | distance from the last keyframe that makes a new one |
| `keyframe_yaw_rad` | 0.52 | yaw difference (30 deg) that makes a new one |
| `min_keyframe_points` | 300 | minimum points of the query cloud (within `max_radius`, after the voxel reduction) |
| `max_keyframes` | 600 | no keyframes beyond this |
| `map_voxel_m` | 0.15 | voxel of the merged map |
| `max_map_points` | 200000 | upper bound of the merged map |
| `scan_context` | 30 rings, 90 sectors, `max_radius` 15, height band 0.15 - 3.0, `search_ratio` 0.1, `ring_blur` 0.25 | descriptor parameters, the same the global search uses; copied into `MapBundle::params` |
| `query_voxel_m` | 0.2 | highest-point voxel of the keyframe scan, like `global_reloc.query_voxel_size` |
| `height_offset` | 0.0 | height of `base_link` above the floor (`baseHeightAboveGround()`), same meaning as in `buildQueryPoints` |
| `ground_z` | 0.0 | map z of the floor, written to `MapBundle::ground_z` |
| `sensor_height` | 0.0 | informational, `MapBundle::sensor_height` |

### Snapshot

`snapshot()` returns an immutable copy: `bundle` (`augment_count` 1, `augment_offset` 0, empty `map_pcd_path`, the keyframes in the map frame; it passes `validateMapBundle()` as soon as there is one keyframe, an empty builder gives an empty bundle that does not), `map_points` (voxel centroids in the map frame), `version`, `keyframe_count`, `dropped_voxels`. The same `shared_ptr` is returned until a keyframe is added or a non-empty builder is reset, so it is cheap to poll; building a new one copies the descriptors and points (about 4 ms for 600 keyframes / 200k points). `reset()` clears everything, keeps the version increasing and restarts keyframe ids at 0. Map points are in insertion order, so identical input gives an identical snapshot.

### Contracts

- The builder only sees MAP-frame data and stores no odom-frame data. After a `map->odom` change (LIO restart, relocalization jump) the caller passes the scans that follow in the new map frame; older keyframes and points keep the map-frame coordinates they were added with. Nothing to do inside the builder. The caller must add scans only while its map->base pose is trustworthy: a scan registered with a wrong `map->odom` puts a second copy of the walls into the map.
- Search: the bundle works unchanged with `searchCandidates`, `searchLocalThenGlobal` and `PositionPrior` (keyframe `xy` in the map frame).
- Keyframes have one real descriptor each and sit on the driven path (1 m apart at most in the sense of the criterion), so a query stands somewhere between them.

### Measured (synthetic 28 x 15 m arena with boxes and an L wall, drive of 90 m, scan every 0.3 m, 10 % dropout, 2 cm noise; `test_self_map`)

- 304 scans give 83 keyframes and 18.3k map points. Off-path poses (random, 1 - 2 m from the nearest keyframe, random yaw, 150 queries): top-15 contains a candidate within 2.5 m and 3 sectors for 91 % (95 % for the position alone), top-1 38 %. Poses 0.2 - 0.7 m from a keyframe: top-1 98 %, top-15 100 %. With a 4 m `PositionPrior` top-1 rises from 37 % to 75 %. So the list is what counts: the node verifies it with GICP and the yaw sweep, as for a prior bundle.
- The nearest-neighbour inlier ratio (0.15 m) of the query against the snapshot map is 1.0 at the true pose and 0.04 on average (max 0.21) at a wrong pose.
- A rigid change of the fed frame halfway through (2 cm / 0.1 deg registration error) leaves the map consistent: 18.6k points (reference 18.3k), south wall thickness 8 cm (reference 5 cm); a 0.5 m / 3 deg inconsistent feed gives 26.6k points and a 63 cm thick wall.
- 600 keyframes x 1500 points: `addScan` 0.3 ms each (0.19 s total, Release build); snapshot of 200k points 4 ms.

Limitations: no loop closure or pose graph (the self map is as good as the poses it is fed, drift is not corrected); no dynamic object removal; the map is never pruned (it stops growing at `max_keyframes` / `max_map_points`); keyframe descriptors are not augmented, so search from a pose far from the driven path is weaker than from a prior bundle.

## Dependencies

- ROS2 Jazzy
- small_gicp
- pcl
- OpenMP

## Build

```zsh
mkdir -p ~/ros2_ws/src
cd ~/ros2_ws/src

git clone https://github.com/SMBU-PolarBear-Robotics-Team/small_gicp_relocalization.git

cd ..
```

1. Install dependencies

    ```zsh
    rosdepc install -r --from-paths src --ignore-src --rosdistro $ROS_DISTRO -y
    ```

2. Build

    ```zsh
    colcon build --symlink-install --cmake-args -DCMAKE_BUILD_TYPE=release
    ```

## Usage

1. Set prior pointcloud file in [launch file](launch/small_gicp_relocalization_launch.py)

2. Adjust the transformation between `base_frame` and `lidar_frame`

    The `global_pcd_map` output by an external LIO is strictly based on the `lidar_odom` frame. However, the initial position of the robot is typically defined by the `base_link` frame within the `odom` coordinate system. To address this discrepancy, the code listens for the coordinate transformation from `base_frame`(velocity_reference_frame) to `lidar_frame`, allowing the `global_pcd_map` to be converted into the `odom` coordinate system.

    If not set, empty transformation will be used.

3. Run

    ```zsh
    ros2 launch small_gicp_relocalization small_gicp_relocalization_launch.py
    ```
