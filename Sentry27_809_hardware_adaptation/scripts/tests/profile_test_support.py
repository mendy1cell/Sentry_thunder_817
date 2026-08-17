from __future__ import annotations

import hashlib
import subprocess
import sys
import tempfile
from datetime import UTC, datetime
from pathlib import Path


SCRIPTS_DIR = Path(__file__).resolve().parents[1]
VALIDATOR = SCRIPTS_DIR / "validate_robot_profile.py"
COMPLETE_PROFILE = Path(__file__).parent / "fixtures" / "complete_sentry27.yaml"
EVIDENCE_CONTENT = b"synthetic profile evidence\n"


def complete_text() -> str:
    return COMPLETE_PROFILE.read_text(encoding="utf-8")


def replace_once(old: str, new: str) -> str:
    profile = complete_text()
    if profile.count(old) != 1:
        raise AssertionError(f"fixture fragment is not unique: {old!r}")
    return profile.replace(old, new, 1)


def run_profile(profile_text: str) -> subprocess.CompletedProcess[str]:
    with tempfile.TemporaryDirectory() as temp_dir:
        root = Path(temp_dir)
        evidence_path = root / "evidence.bin"
        evidence_path.write_bytes(EVIDENCE_CONTENT)
        timestamp = datetime.now(UTC).replace(microsecond=0).isoformat().replace("+00:00", "Z")
        materialized = profile_text.replace("__EVIDENCE_PATH__", evidence_path.name)
        materialized = materialized.replace("__EVIDENCE_SHA256__", hashlib.sha256(EVIDENCE_CONTENT).hexdigest())
        materialized = materialized.replace("__COLLECTED_AT__", timestamp)
        materialized = materialized.replace("__SOURCE_DATE__", timestamp)
        profile_path = root / "profile.yaml"
        profile_path.write_text(materialized, encoding="utf-8")
        return subprocess.run(
            [sys.executable, str(VALIDATOR), str(profile_path)],
            capture_output=True,
            check=False,
            text=True,
            timeout=5,
        )
