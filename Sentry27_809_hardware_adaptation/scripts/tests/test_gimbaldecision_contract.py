"""Task 19 contract test: Gimbaldecision.msg must reference an existing type.

The HERO base declares ``Target[] targets`` in Gimbaldecision.msg but no
``Target.msg`` exists anywhere in the repository, so the interfaces package
fails during rosidl type-description generation. The documented payload of the
array is the self-aim target priority list (type/priority/distance), which is
exactly the payload of the existing ``TargetSwitch.msg`` (``string type``,
``uint8 priority``, ``float32 distance``); the decision consumer
``decision/bt/include/behavior_node.hpp`` (AutoAimManagerNode::tick, line 340)
fills a ``std::vector<interfaces::msg::TargetSwitch>`` with precisely those
three fields. This test locks Gimbaldecision to ``TargetSwitch[]`` and forbids
a speculative ``Target.msg``.

Standard-library only: no ROS, no colcon, no third-party imports.
"""

from __future__ import annotations

import re
import unittest
from pathlib import Path

# scripts/tests/test_gimbaldecision_contract.py -> repo root
_REPO_ROOT = Path(__file__).resolve().parents[2]
_MSG_DIR = _REPO_ROOT / "interfaces" / "interfaces" / "msg"
_CMAKELISTS = _MSG_DIR.parent / "CMakeLists.txt"

_GIMBAL_DECISION = _MSG_DIR / "Gimbaldecision.msg"
_TARGET_SWITCH = _MSG_DIR / "TargetSwitch.msg"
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


class GimbaldecisionContractTests(unittest.TestCase):
    """Gimbaldecision must reference the existing TargetSwitch type."""

    def test_gimbaldecision_uses_target_switch_array(self) -> None:
        element_type = _array_element_type(_GIMBAL_DECISION, "targets")
        self.assertEqual(
            element_type,
            "TargetSwitch",
            "Gimbaldecision.targets must use TargetSwitch[] (the undefined "
            f"'Target[]' reference is present: '{element_type}[]')",
        )

    def test_target_switch_message_exists_in_package(self) -> None:
        self.assertTrue(
            _TARGET_SWITCH.is_file(),
            "TargetSwitch.msg must exist in the interfaces package",
        )

    def test_target_switch_matches_decision_priority_schema(self) -> None:
        """The decision schema is target type/priority/distance."""
        fields = _declared_fields(_TARGET_SWITCH)
        for required in ("type", "priority", "distance"):
            self.assertIn(
                required,
                fields,
                f"TargetSwitch.msg must declare '{required}' for the "
                "self-aim priority-list consumer",
            )

    def test_target_switch_is_in_generation_list(self) -> None:
        self.assertIn(
            "TargetSwitch.msg",
            _generated_msg_names(),
            "TargetSwitch.msg must be listed in rosidl_generate_interfaces",
        )

    def test_no_speculative_target_message(self) -> None:
        self.assertFalse(
            _SPECULATIVE_TARGET.is_file(),
            "Target.msg must not be invented; Gimbaldecision must reuse "
            "the existing TargetSwitch type",
        )
        self.assertNotIn(
            "Target.msg",
            _generated_msg_names(),
            "CMakeLists.txt must not list a speculative Target.msg",
        )


if __name__ == "__main__":
    unittest.main()
