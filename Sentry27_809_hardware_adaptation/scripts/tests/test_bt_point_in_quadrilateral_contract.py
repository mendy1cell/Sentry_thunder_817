"""Task 20 contract test: decision/bt must not register the undefined
PointInQuadrilateralCondition node, and no installed behavior-tree XML may
carry an active <PointInQuadrilateral> element.

Guards two regressions:

1. refree_subscriber_node.cpp must not call
   factory.registerNodeType<PointInQuadrilateralCondition>(...). No
   PointInQuadrilateralCondition class is declared anywhere in the decision/bt
   package, so the registration references an undefined symbol and is a hard
   compile failure for decision_node ('not declared in this scope').
   Re-adding it re-introduces the build blocker.
2. No installed behavior-tree XML may carry an active
   <PointInQuadrilateral> element, because no node implementation is
   registered under that ID. The one historical occurrence lives inside an
   XML comment block in RM_2.xml; it must stay commented.

The active-vs-commented distinction is exercised by stripping XML comments
from the raw text and then searching the remainder. This works on raw text
and is therefore robust to config files that ElementTree cannot parse (some
legacy RM/RMUC configs are not well-formed). The comment stripper is covered
by a self-test against a known-active and a known-commented snippet.

Assertions are on machine-consumed structural tokens only: the C++ template
type PointInQuadrilateralCondition and the XML element start-tag
<PointInQuadrilateral. No prose is asserted.

Standard-library only: no ROS, no colcon, no third-party imports.
"""

from __future__ import annotations

import re
import unittest
from pathlib import Path

# scripts/tests/test_bt_point_in_quadrilateral_contract.py -> repo root
_REPO_ROOT = Path(__file__).resolve().parents[2]
_BT_DIR = _REPO_ROOT / "decision" / "bt"
_XML_DIR = _BT_DIR / "config" / "xml"

# The C++ template type the factory registration instantiates. Asserting its
# absence guards the registration mechanism the compiler consumes.
_REGISTRATION_TYPE = "PointInQuadrilateralCondition"
# The XML element start-tag the BT factory parses and resolves against its
# node registry by the ID "PointInQuadrilateral".
_XML_ELEMENT_TAG = "<PointInQuadrilateral"

# The only historical XML occurrence, held inside a comment in RM_2.xml.
_KNOWN_COMMENTED_FILE = "RM_2.xml"

_XML_COMMENT_RE = re.compile(r"<!--.*?-->", re.DOTALL)


def _strip_xml_comments(text: str) -> str:
    """Remove XML comment blocks (<!-- ... -->) from raw XML text.

    Non-greedy and DOTALL so a multi-line comment collapses to one match.
    Operates on raw text, so it is robust to XML that is not well-formed.
    """
    return _XML_COMMENT_RE.sub("", text)


def _bt_source_files() -> list[Path]:
    """Return decision/bt source/header files the tests inspect."""
    files: list[Path] = []
    files.extend(_BT_DIR.glob("src/*.cpp"))
    files.extend((_BT_DIR / "include").glob("*.hpp"))
    return sorted(f for f in files if f.is_file())


def _active_xml_files_with_element() -> list[Path]:
    """Return config XML files with an active (non-commented) element tag."""
    offenders: list[Path] = []
    if not _XML_DIR.is_dir():
        return offenders
    for xml_file in sorted(_XML_DIR.glob("*.xml")):
        stripped = _strip_xml_comments(xml_file.read_text())
        if _XML_ELEMENT_TAG in stripped:
            offenders.append(xml_file)
    return offenders


class BtPointInQuadrilateralContractTests(unittest.TestCase):
    """Regression guard for the dead PointInQuadrilateral registration."""

    # --- Blocker: undefined PointInQuadrilateralCondition registration -------

    def test_point_in_quadrilateral_condition_not_declared_in_bt_package(
        self,
    ) -> None:
        """No PointInQuadrilateralCondition definition exists in decision/bt.

        Guards against a speculative partial declaration being added back
        without a full implementation plus registration.
        """
        offenders: list[str] = []
        for src in _bt_source_files():
            text = src.read_text(errors="ignore")
            for marker in (
                f"class {_REGISTRATION_TYPE}",
                f"struct {_REGISTRATION_TYPE}",
            ):
                if marker in text:
                    offenders.append(f"{src.relative_to(_REPO_ROOT)}: {marker!r}")
        self.assertEqual(
            offenders,
            [],
            "PointInQuadrilateralCondition must not be declared in decision/bt "
            "without a full implementation; found " + repr(offenders),
        )

    def test_no_bt_source_registers_point_in_quadrilateral_condition(
        self,
    ) -> None:
        """The registration call must stay removed; it references an undefined symbol."""
        offenders: list[str] = []
        for src in _bt_source_files():
            text = src.read_text(errors="ignore")
            if _REGISTRATION_TYPE in text:
                offenders.append(str(src.relative_to(_REPO_ROOT)))
        self.assertEqual(
            offenders,
            [],
            "PointInQuadrilateralCondition registration must stay removed; "
            "it references an undefined symbol and breaks the bt build. "
            "Offending files: " + repr(offenders),
        )

    # --- Blocker: no active <PointInQuadrilateral> element in installed XML ---

    def test_no_active_point_in_quadrilateral_element_in_installed_xml(
        self,
    ) -> None:
        offenders = _active_xml_files_with_element()
        self.assertEqual(
            [p.name for p in offenders],
            [],
            "An active <PointInQuadrilateral> element requires a registered "
            "implementation, which does not exist. It must stay commented or "
            "be removed. Active in: " + repr([p.name for p in offenders]),
        )

    def test_rm2_occurrence_is_commented_not_active(self) -> None:
        """The historical RM_2.xml occurrence must remain inside an XML comment."""
        known = _XML_DIR / _KNOWN_COMMENTED_FILE
        if not known.is_file():
            self.skipTest(f"{_KNOWN_COMMENTED_FILE} not present")
        raw = known.read_text()
        if _XML_ELEMENT_TAG not in raw:
            self.skipTest(
                "RM_2.xml commented PointInQuadrilateral block was removed; "
                "nothing to pin"
            )
        stripped = _strip_xml_comments(raw)
        self.assertNotIn(
            _XML_ELEMENT_TAG,
            stripped,
            "RM_2.xml's PointInQuadrilateral block became active; it must "
            "stay inside an XML comment",
        )

    # --- Robustness: comment stripper distinguishes active from commented -----

    def test_comment_stripper_distinguishes_active_from_commented(self) -> None:
        active = '<root><PointInQuadrilateral x="1"/></root>'
        single_line_comment = '<root><!-- <PointInQuadrilateral x="1"/> --></root>'
        multi_line_comment = (
            "<root>\n"
            "<!-- <Sequence>\n"
            '    <PointInQuadrilateral x="1"/>\n'
            "    </Sequence> -->\n"
            "</root>"
        )
        self.assertIn(_XML_ELEMENT_TAG, _strip_xml_comments(active))
        self.assertNotIn(
            _XML_ELEMENT_TAG, _strip_xml_comments(single_line_comment)
        )
        self.assertNotIn(
            _XML_ELEMENT_TAG, _strip_xml_comments(multi_line_comment)
        )


if __name__ == "__main__":
    unittest.main()
