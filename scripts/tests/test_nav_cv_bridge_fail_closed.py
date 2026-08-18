"""Task 7 contract test: nav_cv_bridge color-map and radar are fail-closed.

Mirrors ``test_bt_build_blockers.py`` (docstring item 3) for the other
color-map consumer: ``decision/bt`` already enforces that color-map inputs have
no machine-specific default and abort startup when absent; ``nav_cv_bridge``
historically violated that contract by defaulting ``color_map_file`` /
``yaml_file`` to the previous robot's ``/home/dji/hero2026_-sentry/...`` home
path and silently tolerating an unreadable map (``cv::imread`` returning an
empty image that ``ReadFileAndCreateMap`` silently ignores).

Guards:

1. No HERO machine-specific path may remain anywhere in the nav_cv_bridge
   source (including the debug ``cv::imwrite`` in ``color_info_map.hpp``).
2. ``color_map_file`` / ``yaml_file`` must default to empty and the
   ``ColorMapModel`` construction must be preceded by an empty-check plus a
   ``throw``, so an unset map aborts startup before the model is built.
3. ``radar_equipped`` must be an explicit boolean parameter gating the
   ``/tracker/radar`` subscription: when false the node must not subscribe and
   must emit no fabricated radar targets (defined empty input).
4. ``mask_id_enabled`` must gate the ``MaskID`` publisher and the color-map
   load, so masking can be disabled while the (still-fabricated-free) map
   fixture is absent.
5. The robot profile (sentry27.yaml) must name the new fields honestly:
   ``radar_equipped: false`` and ``mask_id_enabled: false`` with null map paths
   until the real hardware fact / field map exist.

Standard-library only: no ROS, no colcon, no third-party imports.
"""

from __future__ import annotations

import unittest
from pathlib import Path

from scripts.ws_paths import repo_root

_REPO_ROOT = repo_root()
_BRIDGE_DIR = _REPO_ROOT / "navigation" / "nav_cv_bridge"
_AUTOAIM_CPP = _BRIDGE_DIR / "src" / "autoaim_tracker.cpp"
_AUTOAIM_HPP = _BRIDGE_DIR / "include" / "nav_cv_bridge" / "autoaim_tracker.hpp"
_COLOR_MAP_HPP = _BRIDGE_DIR / "include" / "nav_cv_bridge" / "color_info_map.hpp"
_PROFILE = (
    _REPO_ROOT / "navigation" / "hero2025_nav_bringup" / "config"
    / "robot_profiles" / "sentry27.yaml"
)

_HERO_HOME_PREFIXES = ("/home/dji/", "/home/z/", "/home/dji")


def _source_files() -> list[Path]:
    files = [_AUTOAIM_CPP, _AUTOAIM_HPP, _COLOR_MAP_HPP]
    return [f for f in files if f.is_file()]


class NavCvBridgeFailClosedContractTests(unittest.TestCase):
    """nav_cv_bridge must not carry machine-specific or silently-empty inputs."""

    # --- Blocker 1: no machine-specific paths ----------------------------------

    def test_no_hero_home_path_in_nav_cv_bridge_source(self) -> None:
        for source in _source_files():
            text = source.read_text()
            for prefix in _HERO_HOME_PREFIXES:
                self.assertNotIn(
                    prefix,
                    text,
                    f"{source.name} must not embed HERO home path {prefix}",
                )

    def test_color_map_debug_imwrite_removed(self) -> None:
        text = _COLOR_MAP_HPP.read_text()
        self.assertNotIn(
            "imwrite",
            text,
            "color_info_map.hpp must not write a debug image to a "
            "machine-specific path",
        )

    # --- Blocker 2: empty defaults + fail-closed before model construction -----

    def test_color_map_params_default_empty_before_model(self) -> None:
        text = _AUTOAIM_CPP.read_text()
        construct_idx = text.find("make_shared<colorMap::ColorMapModel>")
        self.assertGreater(
            construct_idx,
            0,
            "ColorMapModel construction must exist in autoaim_tracker.cpp",
        )
        before = text[:construct_idx]
        for param in ("color_map_file", "yaml_file"):
            self.assertIn(
                f'"{param}"',
                before,
                f"color-map parameter {param} must be declared before ColorMapModel",
            )
        self.assertIn(
            'declare_parameter("color_map_file", "")',
            before,
            "color_map_file must default to empty string (no machine path)",
        )
        self.assertIn(
            'declare_parameter("yaml_file", "")',
            before,
            "yaml_file must default to empty string (no machine path)",
        )

    def test_color_map_fail_closed_guard_before_model(self) -> None:
        text = _AUTOAIM_CPP.read_text()
        make_idx = text.find("make_shared<colorMap::ColorMapModel>")
        self.assertGreater(make_idx, 0)
        before = text[:make_idx]
        self.assertIn(
            ".empty()",
            before,
            "an empty-check must precede ColorMapModel construction",
        )
        throw_idx = before.rfind("throw")
        self.assertGreater(
            throw_idx,
            0,
            "a throw must precede ColorMapModel construction as fail-closed guard",
        )

    def test_color_map_model_validated_after_construction(self) -> None:
        text = _AUTOAIM_CPP.read_text()
        make_idx = text.find("make_shared<colorMap::ColorMapModel>")
        self.assertGreater(make_idx, 0)
        after = text[make_idx:]
        self.assertIn(
            "IsValid",
            after,
            "the loaded ColorMapModel must be validated (IsValid) after "
            "construction so an unreadable map fails closed",
        )

    # --- Blocker 3: explicit radar availability ---------------------------------

    def test_radar_equipped_parameter_declared_false(self) -> None:
        text = _AUTOAIM_CPP.read_text()
        self.assertIn(
            'declare_parameter<bool>("radar_equipped", false)',
            text,
            "radar_equipped must be an explicit boolean defaulting to false",
        )

    def test_radar_subscription_gated_on_radar_equipped(self) -> None:
        text = _AUTOAIM_CPP.read_text()
        self.assertIn(
            "if (radar_equipped)",
            text,
            "/tracker/radar subscription must be gated on radar_equipped",
        )
        # The radar subscription itself must still exist for the equipped path.
        self.assertIn(
            '"/tracker/radar"',
            text,
            "/tracker/radar subscription must exist for the equipped path",
        )

    # --- Blocker 4: MaskID gated on an explicit toggle ---------------------------

    def test_mask_id_enabled_parameter_declared(self) -> None:
        text = _AUTOAIM_CPP.read_text()
        self.assertIn(
            'declare_parameter<bool>("mask_id_enabled"',
            text,
            "mask_id_enabled must be an explicit boolean parameter",
        )

    def test_mask_publisher_gated_on_mask_id_enabled(self) -> None:
        text = _AUTOAIM_CPP.read_text()
        self.assertIn(
            "if (mask_id_enabled)",
            text,
            "MaskID publisher must be gated on mask_id_enabled",
        )

    # --- Config surface: the robot profile names the fields honestly -------------

    def test_sentry27_profile_declares_fail_closed_perception(self) -> None:
        text = _PROFILE.read_text()
        self.assertIn("radar_equipped: false", text)
        self.assertIn("mask_id_enabled: false", text)
        self.assertIn("color_map_file: null", text)
        self.assertIn("yaml_file: null", text)


if __name__ == "__main__":
    unittest.main()
