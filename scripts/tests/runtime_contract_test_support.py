from __future__ import annotations

import hashlib
import shutil
import subprocess
import sys
import tempfile
from dataclasses import dataclass
from pathlib import Path
from typing import TypeAlias

import yaml


JsonScalar: TypeAlias = str | int | float | bool | None
JsonValue: TypeAlias = JsonScalar | list["JsonValue"] | dict[str, "JsonValue"]
JsonMap: TypeAlias = dict[str, JsonValue]

from scripts.ws_paths import repo_root

ROOT = repo_root()
CONTRACTS = ROOT / "navigation" / "hero2025_nav_bringup" / "config" / "contracts"
VALIDATOR = ROOT / "scripts" / "validate_runtime_contracts.py"


@dataclass(frozen=True, slots=True)
class ContractFixture:
    mutation: tuple[str, str, JsonValue] | None = None
    malformed: tuple[str, str] | None = None
    malformed_bytes: tuple[str, bytes] | None = None
    missing: str | None = None


def _mapping(value: JsonValue, path: str) -> JsonMap:
    if not isinstance(value, dict):
        raise AssertionError(f"{path}: fixture path is not a mapping")
    return value


def _set_path(document: JsonMap, path: str, value: JsonValue) -> None:
    components = path.split(".")
    current = document
    for component in components[:-1]:
        current = _mapping(current[component], component)
    current[components[-1]] = value


def _refresh_digest(contracts_dir: Path, filename: str) -> None:
    if filename not in ("localization.yaml", "control.yaml", "referee.yaml"):
        return
    contract_path = contracts_dir / filename
    launch_path = contracts_dir / "launch_modes.yaml"
    launch: JsonMap = yaml.safe_load(launch_path.read_text(encoding="utf-8"))
    digests = _mapping(launch["contract_digests"], "contract_digests")
    entry = _mapping(digests[filename.removesuffix(".yaml")], filename)
    entry["sha256"] = hashlib.sha256(contract_path.read_bytes()).hexdigest()
    launch_path.write_text(yaml.safe_dump(launch, sort_keys=False), encoding="utf-8")


def run_contract_cli(
    fixture: ContractFixture | None = None,
    mode: str | None = None,
) -> subprocess.CompletedProcess[str]:
    selected = fixture if fixture is not None else ContractFixture()
    with tempfile.TemporaryDirectory() as temp_dir:
        contracts_dir = Path(temp_dir) / "contracts"
        shutil.copytree(CONTRACTS, contracts_dir)
        if selected.mutation is not None:
            filename, path, value = selected.mutation
            contract_path = contracts_dir / filename
            document: JsonMap = yaml.safe_load(contract_path.read_text(encoding="utf-8"))
            _set_path(document, path, value)
            contract_path.write_text(yaml.safe_dump(document, sort_keys=False), encoding="utf-8")
            _refresh_digest(contracts_dir, filename)
        if selected.malformed is not None:
            filename, content = selected.malformed
            (contracts_dir / filename).write_text(content, encoding="utf-8")
        if selected.malformed_bytes is not None:
            filename, content = selected.malformed_bytes
            (contracts_dir / filename).write_bytes(content)
        if selected.missing is not None:
            (contracts_dir / selected.missing).unlink()
        command = [sys.executable, str(VALIDATOR), str(contracts_dir)]
        if mode is not None:
            command.extend(("--mode", mode))
        return subprocess.run(
            command,
            capture_output=True,
            check=False,
            text=True,
            timeout=5,
        )
