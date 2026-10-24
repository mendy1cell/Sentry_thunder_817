"""scripts/nav_record.sh with a fake `ros2` (and `timeout`) on PATH."""

from __future__ import annotations

import os
import re
import shutil
import stat
import subprocess
from pathlib import Path

import pytest

SCRIPT = Path(__file__).resolve().parents[1] / "nav_record.sh"
STANDARD_TOPICS = [
    "/tf", "/tf_static", "/localization/odometry", "/localization/state", "/localization/pose_trusted",
    "/localization/reloc_status", "/goal_pose", "/initialpose", "/plan", "/local_plan", "/cmd_vel_chassis",
    "/control/nav_cmd_vel", "/cmd_vel_controller", "/navigate_to_pose/_action/status",
    "/navigate_to_pose/_action/feedback", "/rosout",
]

pytestmark = pytest.mark.skipif(shutil.which("bash") is None, reason="bash not available")


def make_fake(directory: Path, name: str, body: str) -> None:
    path = directory / name
    path.write_text("#!/usr/bin/env bash\n" + body)
    path.chmod(path.stat().st_mode | stat.S_IXUSR)


class FakeEnv(tuple):
    """(bindir, log, env) whose repr never prints the environment."""

    def __repr__(self) -> str:
        return "FakeEnv(...)"


@pytest.fixture()
def fake_env(tmp_path):
    bindir = tmp_path / "bin"
    bindir.mkdir()
    log = tmp_path / "calls.log"
    # one call = argument-per-line block ended by a line "--"
    make_fake(bindir, "ros2", 'printf "%s\\n" "$@" >> "$FAKE_LOG"; echo "--" >> "$FAKE_LOG"\n'
                              'if [ "$1" = pkg ] && [ -n "${FAKE_NO_MCAP:-}" ]; then exit 1; fi\n'
                              'if [ "$1" = bag ] && [ -n "${FAKE_RECORD_RC:-}" ]; then exit "$FAKE_RECORD_RC"; fi\n'
                              "exit 0\n")
    env = dict(os.environ, PATH=f"{bindir}:{os.environ['PATH']}", FAKE_LOG=str(log))
    env.pop("FAKE_NO_MCAP", None)
    return FakeEnv((bindir, log, env))


def calls(log: Path) -> list[list[str]]:
    if not log.exists():
        return []
    blocks, cur = [], []
    for line in log.read_text().splitlines():
        if line == "--":
            blocks.append(cur)
            cur = []
        else:
            cur.append(line)
    return blocks


def topics_of(call: list[str]) -> list[str]:
    out = call[call.index("-o") + 1]
    return [a for a in call if a.startswith("/") and a != out]


def record_call(log: Path) -> list[str]:
    found = [c for c in calls(log) if c[:2] == ["bag", "record"]]
    assert len(found) == 1, calls(log)
    return found[0]


def run(*args: str, env) -> subprocess.CompletedProcess[str]:
    return subprocess.run([str(SCRIPT), *args], capture_output=True, text=True, env=env, timeout=30, check=False)


def test_script_is_executable_and_syntax_ok():
    assert os.access(SCRIPT, os.X_OK)
    assert subprocess.run(["bash", "-n", str(SCRIPT)], check=False).returncode == 0
    assert "set -euo pipefail" in SCRIPT.read_text()


def test_records_standard_topics_into_outdir(fake_env, tmp_path):
    _, log, env = fake_env
    result = run("-o", str(tmp_path / "bags"), env=env)
    assert result.returncode == 0, result.stderr
    call = record_call(log)
    assert topics_of(call) == STANDARD_TOPICS
    assert "--include-hidden-topics" in call  # the *_action/* topics are hidden
    out = call[call.index("-o") + 1]
    assert out.startswith(str(tmp_path / "bags") + "/nav_run_") and re.search(r"nav_run_\d{8}_\d{6}$", out)
    assert (tmp_path / "bags").is_dir()
    assert call[call.index("-s") + 1] == "mcap"
    assert "timeout" not in " ".join(call)


def test_prints_exact_report_command(fake_env, tmp_path):
    _, log, env = fake_env
    result = run("-o", str(tmp_path / "out dir"), env=env)
    bag = record_call(log)[record_call(log).index("-o") + 1]
    quoted = bag.replace(" ", "\\ ")
    assert f"python3 scripts/nav_report.py {quoted} -o reports/nav/{Path(bag).name}.html" in result.stdout
    assert "--map navigation/hero2025_nav_bringup/maps/rmul_2027.yaml" in result.stdout


def test_falls_back_to_sqlite3_without_mcap_plugin(fake_env, tmp_path):
    _, log, env = fake_env
    env["FAKE_NO_MCAP"] = "1"
    assert run("-o", str(tmp_path), env=env).returncode == 0
    assert record_call(log)[record_call(log).index("-s") + 1] == "sqlite3"


def test_duration_wraps_record_in_timeout_with_sigint(fake_env, tmp_path):
    bindir, log, env = fake_env
    make_fake(bindir, "timeout", 'printf "TIMEOUT %s\\n" "$@" >> "$FAKE_LOG.timeout"; shift 2; exec "$@"\n')
    result = run("-d", "7.5", "-o", str(tmp_path), env=env)
    assert result.returncode == 0, result.stderr
    assert Path(str(log) + ".timeout").read_text().split()[:5] == ["TIMEOUT", "--signal=INT", "TIMEOUT", "7.5", "TIMEOUT"]
    assert record_call(log)  # ros2 bag record still ran, via timeout


def test_timeout_exit_124_counts_as_success(fake_env, tmp_path):
    bindir, _, env = fake_env
    make_fake(bindir, "timeout", "exit 124\n")
    assert run("-d", "1", "-o", str(tmp_path), env=env).returncode == 0


@pytest.mark.parametrize("bad", ["0", "abc", "-3", "1e3", ""])
def test_bad_duration_rejected_before_recording(fake_env, tmp_path, bad):
    _, log, env = fake_env
    result = run("-d", bad, "-o", str(tmp_path), env=env)
    if bad == "":
        assert result.returncode == 0  # empty means "no duration"
        return
    assert result.returncode == 1 and "Duration must be" in result.stderr
    assert calls(log) == []


def test_no_rosout_and_extra_topics(fake_env, tmp_path):
    _, log, env = fake_env
    result = run("--no-rosout", "--extra", "/foo  /bar/baz", "-o", str(tmp_path), env=env)
    assert result.returncode == 0, result.stderr
    topics = topics_of(record_call(log))
    assert topics == [t for t in STANDARD_TOPICS if t != "/rosout"] + ["/foo", "/bar/baz"]


def test_outdir_with_spaces_and_metacharacters_is_quoted(fake_env, tmp_path):
    _, log, env = fake_env
    tricky = tmp_path / "my bags; touch PWNED $(id)"
    result = run("-o", str(tricky), "--extra", "/a;b", env=env)
    assert result.returncode == 0, result.stderr
    call = record_call(log)
    assert call[call.index("-o") + 1].startswith(str(tricky) + "/nav_run_")
    assert "/a;b" in call  # a single argument, not interpreted
    assert not (tmp_path / "PWNED").exists() and not Path("PWNED").exists()


def test_record_failure_is_reported(fake_env, tmp_path):
    _, _, env = fake_env
    env["FAKE_RECORD_RC"] = "3"
    result = run("-o", str(tmp_path), env=env)
    assert result.returncode == 3 and "failed with exit code 3" in result.stderr


def test_missing_ros2_is_reported(tmp_path):
    bindir = tmp_path / "only_dirname"
    bindir.mkdir()
    (bindir / "dirname").symlink_to(shutil.which("dirname"))
    env = dict(os.environ, PATH=str(bindir))
    result = subprocess.run([shutil.which("bash"), str(SCRIPT), "-o", str(tmp_path)], capture_output=True, text=True,
                            env=env, timeout=30, check=False)
    assert result.returncode == 1 and "ros2 not found" in result.stderr


def test_unknown_option_and_missing_value(fake_env):
    _, log, env = fake_env
    result = run("--bogus", env=env)
    assert result.returncode == 1 and "Unexpected argument" in result.stderr
    result = run("-o", env=env)
    assert result.returncode == 1 and "Missing value" in result.stderr
    assert calls(log) == []


def test_help_exits_zero(fake_env):
    _, log, env = fake_env
    result = run("--help", env=env)
    assert result.returncode == 0 and "--no-rosout" in result.stdout and calls(log) == []
