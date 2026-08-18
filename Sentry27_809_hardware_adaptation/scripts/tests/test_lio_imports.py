"""Contract tests for the Super-LIO source import manifest."""

from __future__ import annotations

import copy
import hashlib
import json
import shutil
import tempfile
import unittest
from pathlib import Path

from scripts.validate_lio_imports import (
    IMPORT_ROOT,
    MANIFEST_PATH,
    errors,
    load_manifest,
)
from scripts.ws_paths import repo_root

REPO = repo_root()


class LioImportBasicsTests(unittest.TestCase):
    def test_portable_validation_passes(self) -> None:
        manifest = load_manifest()
        self.assertEqual(errors(manifest), [])

    def test_manifest_covers_every_imported_file(self) -> None:
        manifest = load_manifest()
        expected = {entry["path"] for entry in manifest["files"]}
        expected.update(manifest.get("adaptation", {}))
        actual = {
            p.relative_to(IMPORT_ROOT).as_posix()
            for p in IMPORT_ROOT.rglob("*")
            if p.is_file()
            and p.relative_to(IMPORT_ROOT).as_posix()
            not in ("import_manifest.json", "SOURCE.md", "README.md")
        }
        self.assertEqual(actual, expected)

    def test_source_and_license_present(self) -> None:
        self.assertTrue((IMPORT_ROOT / "SOURCE.md").is_file())
        for package in ("basic", "super_lio"):
            self.assertTrue((IMPORT_ROOT / package / "package.xml").is_file())
            self.assertTrue((IMPORT_ROOT / package / "CMakeLists.txt").is_file())


class LioImportMutationTests(unittest.TestCase):
    def setUp(self) -> None:
        self._temporary = tempfile.TemporaryDirectory()
        self.backup = IMPORT_ROOT
        self._temporary_dir = Path(self._temporary.name)
        self.mirror = self._temporary_dir / "super_lio"
        shutil.copytree(IMPORT_ROOT, self.mirror)

    def tearDown(self) -> None:
        self._temporary.cleanup()

    def _errors(self, mutate) -> list[str]:
        mutate(self.mirror)
        manifest = json.loads((self.mirror / "import_manifest.json").read_text())
        return errors(manifest, self.mirror)

    def test_digest_mutation_rejected(self) -> None:
        problems = self._errors(
            lambda root: (root / "basic" / "CMakeLists.txt").write_text(
                (root / "basic" / "CMakeLists.txt").read_text() + "\n"
            )
        )
        self.assertTrue(any("digest mismatch" in p for p in problems))

    def test_extra_untracked_file_rejected(self) -> None:
        problems = self._errors(
            lambda root: (root / "basic" / "extra.hpp").write_text("x")
        )
        self.assertTrue(any("not in manifest" in p for p in problems))

    def test_missing_manifest_entry_rejected(self) -> None:
        def mutate(root: Path) -> None:
            manifest = json.loads((root / "import_manifest.json").read_text())
            manifest["files"].append(
                {"path": "basic/nonexistent.hpp", "sha256": "0" * 64}
            )
            (root / "import_manifest.json").write_text(json.dumps(manifest))

        problems = self._errors(mutate)
        self.assertTrue(any("missing from tree" in p for p in problems))

    def test_excluded_artifact_rejected(self) -> None:
        problems = self._errors(
            lambda root: (root / "super_lio" / "map" / "noise.pcd").write_bytes(
                b"\x00"
            )
        )
        self.assertTrue(any("excluded artifact" in p for p in problems))

    def test_duplicate_manifest_path_rejected(self) -> None:
        def mutate(root: Path) -> None:
            manifest = json.loads((root / "import_manifest.json").read_text())
            manifest["files"].append(copy.deepcopy(manifest["files"][0]))
            (root / "import_manifest.json").write_text(json.dumps(manifest))

        problems = self._errors(mutate)
        self.assertTrue(any("duplicate path" in p for p in problems))

    def test_commit_mutation_rejected(self) -> None:
        def mutate(root: Path) -> None:
            manifest = json.loads((root / "import_manifest.json").read_text())
            manifest["authoritative_commit"] = "0" * 40
            (root / "import_manifest.json").write_text(json.dumps(manifest))

        with self.assertRaises(Exception):
            self._errors(mutate)
if __name__ == "__main__":
    unittest.main()
