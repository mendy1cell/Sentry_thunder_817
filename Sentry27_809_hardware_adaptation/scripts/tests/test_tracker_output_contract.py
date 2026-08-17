"""Task 19 contract test: TrackerOutput.msg must reference an existing type.

The HERO base declares ``Target[] targets`` in TrackerOutput.msg but no
``Target.msg`` exists anywhere in the repository, so the interfaces package
fails during rosidl type-description generation. The only consumer,
``perception/nav_cv_bridge/src/autoaim_tracker.cpp`` (autoaimCallback, line
61), reads only ``target.id`` and ``target.position`` from each element, which
is exactly the payload of the existing ``GlobalTarget.msg`` (``string id``,
``geometry_msgs/Point position``). This test locks TrackerOutput to
``GlobalTarget[]`` and forbids a speculative ``Target.msg``.

Standard-library only: no ROS, no colcon, no third-party imports.
"""

from __future__ import annotations

import re
import unittest
from pathlib import Path

# scripts/tests/test_tracker_output_contract.py -> repo root
_REPO_ROOT = Path(__file__).resolve().parents[2]
_MSG_DIR = _REPO_ROOT / "interfaces" / "interfaces" / "msg"
_CMAKELISTS = _MSG_DIR.parent / "CMakeLists.txt"

_TRACKER_OUTPUT = _MSG_DIR / "TrackerOutput.msg"
_GLOBAL_TARGET = _MSG_DIR / "GlobalTarget.msg"
_SPECULATIVE_TARGET = _MSG_DIR / "Target.msg"


def _strip_comment(line: str) -> str:
    return line.split("#", 1)[0].strip()


def _array_element_type(msg_file: Path, field: str) -> str:
    """Return the element type of a ``Type[] field`` line in an .msg file."""
    for line in msg_file.read_text().splitlines():
        parts = _strip_comment(line).split()
        if len(parts) >= 2 and parts[1] == field:
            return parts[0].replace("[]", "")
    raise AssertionError(f"no '{field}[]' field found in {msg_file.name}")


def _generated_msg_names() -> set[str]:
    """Names of .msg files listed in rosidl_generate_interfaces."""
    text = _CMAKELISTS.read_text()
    return {m for m in re.findall(r'"msg/([A-Za-z0-9_]+\.msg)"', text)}


def _declared_fields(msg_file: Path) -> list[str]:
    """Field names declared in an .msg file, comments and blanks stripped."""
    fields: list[str] = []
    for line in msg_file.read_text().splitlines():
        cleaned = _strip_comment(line)
        if not cleaned:
            continue
        fields.append(cleaned.split()[1])
    return fields


class TrackerOutputContractTests(unittest.TestCase):
    """TrackerOutput must reference the existing GlobalTarget type."""

    def test_tracker_output_uses_global_target_array(self) -> None:
        element_type = _array_element_type(_TRACKER_OUTPUT, "targets")
        self.assertEqual(
            element_type,
            "GlobalTarget",
            "TrackerOutput.targets must use GlobalTarget[] (the undefined "
            f"'Target[]' reference is present: '{element_type}[]')",
        )

    def test_global_target_message_exists_in_package(self) -> None:
        self.assertTrue(
            _GLOBAL_TARGET.is_file(),
            "GlobalTarget.msg must exist in the interfaces package",
        )

    def test_global_target_matches_consumer_field_access(self) -> None:
        """autoaim_tracker reads only id and position from each target."""
        fields = _declared_fields(_GLOBAL_TARGET)
        for required in ("id", "position"):
            self.assertIn(
                required,
                fields,
                f"GlobalTarget.msg must declare '{required}' for the "
                "autoaim_tracker consumer",
            )

    def test_global_target_is_in_generation_list(self) -> None:
        self.assertIn(
            "GlobalTarget.msg",
            _generated_msg_names(),
            "GlobalTarget.msg must be listed in rosidl_generate_interfaces",
        )

    def test_no_speculative_target_message(self) -> None:
        self.assertFalse(
            _SPECULATIVE_TARGET.is_file(),
            "Target.msg must not be invented; TrackerOutput must reuse "
            "the existing GlobalTarget type",
        )
        self.assertNotIn(
            "Target.msg",
            _generated_msg_names(),
            "CMakeLists.txt must not list a speculative Target.msg",
        )


if __name__ == "__main__":
    unittest.main()
