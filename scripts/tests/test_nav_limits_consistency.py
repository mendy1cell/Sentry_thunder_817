"""Contract: speed/acceleration limits must share one source of truth.

For both ``nav2_params.yaml`` (real) and ``nav2_params_sim.yaml`` (sim):
  * MPC FollowPath.max_velocity == MINCO max_vel
  * MPC FollowPath.max_acceleration == MINCO max_acc <= velocity_smoother max_accel (x, y)
  * velocity_smoother max_velocity (x, y) >= MINCO max_vel
"""

from __future__ import annotations

from pathlib import Path

import pytest
import yaml

CONFIG = Path(__file__).resolve().parents[2] / "navigation" / "hero2025_nav_bringup" / "config"
FILES = ["nav2_params.yaml", "nav2_params_sim.yaml"]


def _limits(name: str) -> dict:
    cfg = yaml.safe_load((CONFIG / name).read_text(encoding="utf-8"))
    mpc = cfg["controller_server"]["ros__parameters"]["FollowPath"]
    minco = cfg["smoother_server"]["ros__parameters"]["minco_smoother"]
    vs = cfg["velocity_smoother"]["ros__parameters"]
    return {
        "mpc_v": mpc["max_velocity"],
        "mpc_a": mpc["max_acceleration"],
        "minco_v": minco["max_vel"],
        "minco_a": minco["max_acc"],
        "vs_v": vs["max_velocity"],
        "vs_a": vs["max_accel"],
    }


@pytest.mark.parametrize("name", FILES)
def test_mpc_and_minco_speed_match(name: str) -> None:
    lim = _limits(name)
    assert lim["mpc_v"] == lim["minco_v"]


@pytest.mark.parametrize("name", FILES)
def test_accel_matches_and_within_smoother(name: str) -> None:
    lim = _limits(name)
    assert lim["mpc_a"] == lim["minco_a"]
    assert lim["minco_a"] <= min(lim["vs_a"][0], lim["vs_a"][1])


@pytest.mark.parametrize("name", FILES)
def test_smoother_velocity_covers_minco(name: str) -> None:
    lim = _limits(name)
    assert min(lim["vs_v"][0], lim["vs_v"][1]) >= lim["minco_v"]
