"""Parity gate between the two nav2 parameter YAMLs.

``nav2_params.yaml`` (real car) and ``nav2_params_sim.yaml`` (sim) must stay in
structural lock-step: same node/section skeleton and, within every shared
section, the same key set. Values are allowed to differ (real-car and sim
legitimately tune the same keys differently), but only where the leaf key is on
the explicit value allowlist. Keys that exist on one side only must be on the
explicit presence allowlist. Anything else is drift and fails the gate.

Allowlist rationale:

  * ``use_sim_time``          -- bool literal capitalization (``false`` vs
                                 ``False``) is cosmetic and injection-rewritten.
  * ``map_yaml_path``         -- removed this task; the prior-map path is now
                                 injected at launch level, not stored in yaml.
  * ``plugins``               -- sim drops ``static_layer`` from the costmap
                                 plugin lists; real keeps it, now wired to
                                 ``nav2_costmap_2d::StaticLayer``.
  * ``static_layer``          -- present in the real-car costmaps only.
  * global_costmap ``width``/``origin_x`` -- both files pin explicit bounds (the
                                 real car runs without a prior map: a 30 x 30 m window
                                 around the start pose; sim pins its 40 x 30 m arena).
                                 Only the extents differ, so only they are allowlisted.
"""

from __future__ import annotations

from pathlib import Path

import yaml

REPO = Path(__file__).resolve().parents[2]
BRINGUP_CONFIG = REPO / "navigation" / "hero2025_nav_bringup" / "config"
REAL = BRINGUP_CONFIG / "nav2_params.yaml"
SIM = BRINGUP_CONFIG / "nav2_params_sim.yaml"

# Leaf keys whose VALUE may differ between the two files for keys present in
# both (matched by leaf key name, so it covers every section that uses them).
ALLOWED_VALUE_DIFF_KEYS = {
    "use_sim_time",           # bool literal capitalization is cosmetic
    "map_yaml_path",          # removed this task; now launch-level injected
    "plugins",                # sim drops static_layer from costmap plugin lists
}

# Full paths (slash-joined, root = yaml top level) allowed to exist on one side
# only. Each is a known, intentional structural difference.
ALLOWED_PRESENCE_DIFFS = {
    # static_layer: sim drops the static_layer plugin; real keeps it, now wired
    # to nav2_costmap_2d::StaticLayer (subscribed to /map via map_server).
    "local_costmap/local_costmap/ros__parameters/static_layer",
    "global_costmap/global_costmap/ros__parameters/static_layer",
}

# Physics-based sim chassis uses a conservative speed profile. Keep these
# exceptions scoped to exact paths so unrelated real/sim drift still fails.
ALLOWED_VALUE_DIFF_PATHS = {
    # Both pin the global costmap extent; real: 30 x 30 m around the start pose
    # (no prior map), sim: its 40 x 30 m arena. height/origin_y happen to agree.
    "global_costmap/global_costmap/ros__parameters/width",
    "global_costmap/global_costmap/ros__parameters/origin_x",
    "controller_server/ros__parameters/min_y_velocity_threshold",
    "controller_server/ros__parameters/FollowPath/max_velocity",
    "controller_server/ros__parameters/FollowPath/max_acceleration",
    "smoother_server/ros__parameters/minco_smoother/max_vel",
    "smoother_server/ros__parameters/minco_smoother/max_acc",
    *(f"velocity_smoother/ros__parameters/{key}" for key in (
        "max_velocity", "min_velocity", "max_accel", "max_decel")),
    # Real car runs the smoother at the 50 Hz controller rate to remove a
    # 50 ms sampling delay; sim keeps 20 Hz.
    "velocity_smoother/ros__parameters/smoothing_frequency",
}


def _load(path: Path) -> dict:
    return yaml.safe_load(path.read_text())


def _collect_diffs(real: dict, sim: dict, path: str = "") -> tuple[list[str], list[str]]:
    """Return (presence_diff_paths, value_diff_paths) for two parallel dicts."""
    presence: list[str] = []
    value: list[str] = []
    keys_real, keys_sim = set(real), set(sim)
    for key in sorted(keys_real - keys_sim):
        presence.append(f"{path}/{key}".lstrip("/"))
    for key in sorted(keys_sim - keys_real):
        presence.append(f"{path}/{key}".lstrip("/"))
    for key in sorted(keys_real & keys_sim):
        child = f"{path}/{key}".lstrip("/")
        real_val, sim_val = real[key], sim[key]
        if isinstance(real_val, dict) and isinstance(sim_val, dict):
            sub_presence, sub_value = _collect_diffs(real_val, sim_val, child)
            presence += sub_presence
            value += sub_value
        elif real_val != sim_val:
            value.append(child)
    return presence, value


def test_both_configs_exist() -> None:
    assert REAL.is_file(), f"{REAL} missing"
    assert SIM.is_file(), f"{SIM} missing"


def test_top_level_skeleton_matches() -> None:
    real = set(_load(REAL))
    sim = set(_load(SIM))
    assert real == sim, (
        f"top-level node/section skeleton drifted:\n"
        f"  only in real: {sorted(real - sim)}\n"
        f"  only in sim : {sorted(sim - real)}"
    )


def test_shared_section_key_sets_match() -> None:
    presence, _ = _collect_diffs(_load(REAL), _load(SIM))
    unexplained = sorted(set(presence) - ALLOWED_PRESENCE_DIFFS)
    assert not unexplained, (
        f"unexplained key presence drift (key on one side only):\n"
        + "\n".join(f"  {p}" for p in unexplained)
    )


def test_shared_section_values_match_or_allowlisted() -> None:
    _, value = _collect_diffs(_load(REAL), _load(SIM))
    unexplained = [
        path for path in value
        if path.rsplit("/", 1)[-1] not in ALLOWED_VALUE_DIFF_KEYS
        and path not in ALLOWED_VALUE_DIFF_PATHS
    ]
    assert not unexplained, (
        f"unexplained value drift (key present in both, value differs):\n"
        + "\n".join(f"  {p}" for p in unexplained)
    )
