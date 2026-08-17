"""Task 5 contract test: decision/bt must not carry HERO machine-specific
build/startup blockers.

Guards three regressions that were removed from the HERO base when adapting
the decision package to the Sentry27 dual-LIO workspace:

1. ``feasibility_calculate_node.hpp`` is included but does not exist anywhere
   in the repository and no symbol it would provide is referenced. Re-adding
   the include re-introduces a hard compile failure for ``decision_node``.
2. ``CMakeLists.txt`` must not add a HERO-specific absolute include directory
   (``/home/dji/.../boost_asio/include``). No source includes a boost/asio
   header, so the path is dead and machine-specific.
3. The color-map parameters must not default to ``/home/z/...`` paths and must
   be fail-closed: when not supplied they must abort startup with a clear
   message naming the parameters, before ``ColorMapModel`` is constructed.

Standard-library only: no ROS, no colcon, no third-party imports.
"""

from __future__ import annotations

import unittest
from pathlib import Path

# scripts/tests/test_bt_build_blockers.py -> repo root
_REPO_ROOT = Path(__file__).resolve().parents[2]
_BT_DIR = _REPO_ROOT / "decision" / "bt"
_CMAKELISTS = _BT_DIR / "CMakeLists.txt"
_THREAD_NODE = _BT_DIR / "include" / "thread_node.hpp"

_COLOR_MAP_PARAMS = ("color_map_yaml_path", "color_map_path")
_HERO_HOME_PREFIXES = ("/home/dji/", "/home/z/")


def _tracked_source_files() -> list[Path]:
    """Return decision/bt source/header/cmake files the test inspects."""
    files: list[Path] = []
    files.append(_CMAKELISTS)
    for header in (_BT_DIR / "include").glob("*.hpp"):
        files.append(header)
    return [f for f in files if f.is_file()]


class BtBuildBlockerContractTests(unittest.TestCase):
    """Regression guard for the HERO machine-specific build/startup blockers."""

    # --- Blocker 1: dead feasibility_calculate_node.hpp include ----------------

    def test_feasibility_calculate_header_does_not_exist_in_repo(self) -> None:
        candidates = list(_REPO_ROOT.rglob("feasibility_calculate_node*"))
        self.assertEqual(
            candidates,
            [],
            f"feasibility_calculate_node must not ship in the repo; found {candidates}",
        )

    def test_no_source_includes_dead_feasibility_calculate_header(self) -> None:
        offenders: list[str] = []
        for source in _tracked_source_files():
            text = source.read_text()
            if "feasibility_calculate_node.hpp" in text:
                offenders.append(str(source.relative_to(_REPO_ROOT)))
        self.assertEqual(
            offenders,
            [],
            "feasibility_calculate_node.hpp is a dead include and must not be referenced",
        )

    # --- Blocker 2: HERO-specific /home/dji boost_asio include directory ------

    def test_cmake_has_no_hero_home_include_directory(self) -> None:
        cmake = _CMAKELISTS.read_text()
        for prefix in _HERO_HOME_PREFIXES:
            self.assertNotIn(
                prefix,
                cmake,
                f"CMakeLists.txt must not reference HERO home path {prefix}",
            )

    def test_no_source_references_boost_asio_header(self) -> None:
        """The removed boost_asio include dir is dead; keep it dead."""
        for source in _tracked_source_files():
            text = source.read_text()
            self.assertNotIn(
                "boost/asio",
                text,
                f"{source.name} must not include a boost/asio header",
            )
            self.assertNotIn(
                "boost_asio/include",
                text,
                f"{source.name} must not reference the HERO boost_asio include dir",
            )

    # --- Blocker 3: color-map parameters must be required and fail-closed -----

    def test_color_map_defaults_are_not_machine_specific(self) -> None:
        text = _THREAD_NODE.read_text()
        for prefix in _HERO_HOME_PREFIXES:
            self.assertNotIn(
                prefix,
                text,
                f"thread_node.hpp must not embed HERO home path {prefix}",
            )

    def test_color_map_parameters_required_and_fail_closed(self) -> None:
        text = _THREAD_NODE.read_text()
        construct_idx = text.find("make_shared<colorMap::ColorMapModel>")
        self.assertGreater(
            construct_idx,
            0,
            "ColorMapModel construction must exist in thread_node.hpp",
        )
        before_construct = text[:construct_idx]

        for param in _COLOR_MAP_PARAMS:
            self.assertIn(
                f'"{param}"',
                before_construct,
                f"color-map parameter {param} must be declared before ColorMapModel",
            )

        # Fail-closed guard: empty/unset values must be rejected with a throw
        # or fatal log before the model is constructed.
        guard_keywords = ("empty", "throw")
        missing = [kw for kw in guard_keywords if kw not in before_construct]
        self.assertEqual(
            missing,
            [],
            "color-map params must be fail-closed (empty check + throw) "
            f"before ColorMapModel; missing keywords: {missing}",
        )

    def test_color_map_model_not_constructed_without_guard(self) -> None:
        """The make_shared<ColorMapModel> call must be preceded by the guard."""
        text = _THREAD_NODE.read_text()
        make_idx = text.find("make_shared<colorMap::ColorMapModel>")
        self.assertGreater(make_idx, 0)
        # The throw must come before the construction call.
        throw_idx = text.rfind("throw", 0, make_idx)
        self.assertGreater(
            throw_idx,
            0,
            "a throw must precede ColorMapModel construction as fail-closed guard",
        )


if __name__ == "__main__":
    unittest.main()
