"""scripts/nav_record.sh with a fake `ros2` (and `timeout`) on PATH."""

from __future__ import annotations

import os
import re
import shutil
import signal
import stat
import subprocess
import time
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


# ---------------------------------------------------------------------------
# --ground-truth: a ros_gz_bridge for the duration of the recording
# ---------------------------------------------------------------------------

BRIDGE_ARGS = [
    "run", "ros_gz_bridge", "parameter_bridge",
    "/world/default/dynamic_pose/info@tf2_msgs/msg/TFMessage[gz.msgs.Pose_V",
    "--ros-args", "-r", "/world/default/dynamic_pose/info:=/sim/ground_truth", "-r", "__node:=nav_record_gt_bridge",
]


def is_running(pid: int) -> bool:
    try:
        state = Path(f"/proc/{pid}/stat").read_text().rsplit(")", 1)[1].split()[0]
    except (OSError, IndexError):
        return False
    return state != "Z"


def wait_for_file(path: Path, timeout: float = 10.0) -> None:
    end = time.monotonic() + timeout
    while time.monotonic() < end:
        if path.exists() and path.read_text().strip():
            return
        time.sleep(0.05)
    raise AssertionError(f"{path} never appeared")


@pytest.fixture()
def gt_env(fake_env, tmp_path):
    """Fake ros2 whose `run` (the bridge) and, on request, `bag record` stay alive until signalled."""
    bindir, log, env = fake_env
    state = tmp_path / "state"
    state.mkdir()
    make_fake(bindir, "ros2", 'printf "%s\\n" "$@" >> "$FAKE_LOG"; echo "--" >> "$FAKE_LOG"\n'
                              'if [ "$1" = pkg ] && [ -n "${FAKE_NO_MCAP:-}" ]; then exit 1; fi\n'
                              'if [ "$1" = run ]; then\n'
                              '  if [ -n "${FAKE_BRIDGE_FAIL:-}" ]; then echo "Package ros_gz_bridge not found" >&2; exit 1; fi\n'
                              '  sleep 300 & echo $! > "$FAKE_STATE/bridge_child.pid"; echo $$ > "$FAKE_STATE/bridge.pid"\n'
                              "  wait; exit 0\n"
                              "fi\n"
                              'if [ "$1" = bag ] && [ -n "${FAKE_RECORD_BLOCK:-}" ]; then\n'
                              '  sleep 300 & SP=$!; trap \'kill $SP 2>/dev/null; exit 0\' INT TERM\n'
                              '  echo up > "$FAKE_STATE/record.started"; wait $SP; exit 0\n'
                              "fi\n"
                              'if [ "$1" = bag ] && [ -n "${FAKE_RECORD_RC:-}" ]; then exit "$FAKE_RECORD_RC"; fi\n'
                              "exit 0\n")
    env = dict(env, FAKE_STATE=str(state))
    yield bindir, log, env, state
    for pid_file in state.glob("*.pid"):  # never leave a sleeper behind, even when a test fails
        try:
            os.kill(int(pid_file.read_text().strip()), signal.SIGKILL)
        except (OSError, ValueError):
            pass


def bridge_pids(state: Path) -> list[int]:
    return [int((state / name).read_text().strip()) for name in ("bridge.pid", "bridge_child.pid")]


def test_ground_truth_starts_the_bridge_and_records_its_topic(gt_env, tmp_path):
    _, log, env, state = gt_env
    result = run("--ground-truth", "-o", str(tmp_path / "bags"), env=env)
    assert result.returncode == 0, result.stderr
    found = calls(log)
    bridge = [c for c in found if c[:1] == ["run"]]
    assert bridge == [BRIDGE_ARGS]
    record = record_call(log)
    assert topics_of(record) == STANDARD_TOPICS + ["/sim/ground_truth"]
    assert found.index(BRIDGE_ARGS) < found.index(record)  # the bridge is up before recording starts
    assert "Ground truth: bridging Gazebo /world/default/dynamic_pose/info -> /sim/ground_truth" in result.stdout
    # the default entity needs no extra report option
    assert "--gt-entity" not in result.stdout
    # normal exit: the bridge (and the node it launched) are gone
    assert not any(is_running(pid) for pid in bridge_pids(state))


def test_ground_truth_entity_and_world_are_passed_through(gt_env, tmp_path):
    _, log, env, state = gt_env
    result = run("--ground-truth", "my_bot", "--gt-world", "rmuc_2027", "--extra", "/foo", "-o", str(tmp_path),
                 env=env)
    assert result.returncode == 0, result.stderr
    bridge = next(c for c in calls(log) if c[:1] == ["run"])
    assert bridge[3] == "/world/rmuc_2027/dynamic_pose/info@tf2_msgs/msg/TFMessage[gz.msgs.Pose_V"
    assert "/world/rmuc_2027/dynamic_pose/info:=/sim/ground_truth" in bridge
    assert topics_of(record_call(log))[-2:] == ["/foo", "/sim/ground_truth"]
    reports = [line for line in result.stdout.splitlines() if "nav_report.py" in line]
    assert len(reports) == 2 and all(line.endswith("--gt-entity my_bot") for line in reports)
    assert not any(is_running(pid) for pid in bridge_pids(state))


def test_ground_truth_entity_is_optional_before_another_option(gt_env, tmp_path):
    _, log, env, _ = gt_env
    result = run("--ground-truth", "--no-rosout", "-o", str(tmp_path), env=env)
    assert result.returncode == 0, result.stderr
    topics = topics_of(record_call(log))
    assert "/rosout" not in topics and topics[-1] == "/sim/ground_truth"
    assert "--gt-entity" not in result.stdout  # default entity sentry_robot


def test_without_ground_truth_no_bridge_is_started(gt_env, tmp_path):
    _, log, env, _ = gt_env
    assert run("-o", str(tmp_path), env=env).returncode == 0
    assert [c for c in calls(log) if c[:1] == ["run"]] == []
    assert "/sim/ground_truth" not in topics_of(record_call(log))


@pytest.mark.parametrize("args", [
    ("--ground-truth", "--gt-world", "a;b"),
    ("--ground-truth", "--gt-world", "$(id)"),
    ("--ground-truth", "--gt-world", "a b"),
    ("--ground-truth", "bad name;touch PWNED"),
    ("--gt-world", "default"),
])
def test_ground_truth_rejects_odd_names_before_starting_anything(gt_env, tmp_path, args):
    _, log, env, _ = gt_env
    result = run(*args, "-o", str(tmp_path), env=env)
    assert result.returncode == 1 and result.stderr.strip()
    assert calls(log) == []
    assert not (tmp_path / "PWNED").exists() and not Path("PWNED").exists()


def test_bridge_that_dies_at_start_aborts_before_recording(gt_env, tmp_path):
    _, log, env, _ = gt_env
    env["FAKE_BRIDGE_FAIL"] = "1"
    result = run("--ground-truth", "-o", str(tmp_path), env=env)
    assert result.returncode == 1
    assert "exited right after start" in result.stderr and "ros_gz_bridge not found" in result.stderr
    assert [c for c in calls(log) if c[:2] == ["bag", "record"]] == []


def test_record_failure_still_stops_the_bridge(gt_env, tmp_path):
    _, _, env, state = gt_env
    env["FAKE_RECORD_RC"] = "3"
    result = run("--ground-truth", "-o", str(tmp_path), env=env)
    assert result.returncode == 3 and "failed with exit code 3" in result.stderr
    assert not any(is_running(pid) for pid in bridge_pids(state))


def test_ctrl_c_stops_the_bridge_and_still_prints_the_report_command(gt_env, tmp_path):
    _, _, env, state = gt_env
    env["FAKE_RECORD_BLOCK"] = "1"
    def default_interrupts() -> None:
        # a test runner started in the background (`cmd &`) has SIGINT ignored, and an ignored
        # signal stays ignored through exec, which would make the script's INT trap a no-op
        signal.signal(signal.SIGINT, signal.SIG_DFL)
        signal.signal(signal.SIGQUIT, signal.SIG_DFL)

    proc = subprocess.Popen([str(SCRIPT), "--ground-truth", "-o", str(tmp_path)], stdout=subprocess.PIPE,
                            stderr=subprocess.PIPE, text=True, env=env, start_new_session=True,
                            preexec_fn=default_interrupts)
    try:
        wait_for_file(state / "record.started")
        pids = bridge_pids(state)
        assert all(is_running(pid) for pid in pids)  # the bridge runs during the recording
        os.killpg(proc.pid, signal.SIGINT)  # what Ctrl-C does: the whole foreground group, not the bridge
        out, err = proc.communicate(timeout=30)
    finally:
        if proc.poll() is None:
            proc.kill()
    assert proc.returncode == 0, err
    assert "Done. Render the report" in out
    assert not any(is_running(pid) for pid in pids)


def test_duration_timeout_stops_the_bridge(gt_env, tmp_path):
    _, _, env, state = gt_env
    if shutil.which("timeout") is None:
        pytest.skip("timeout not available")
    env["FAKE_RECORD_BLOCK"] = "1"
    started = time.monotonic()
    result = run("--ground-truth", "-d", "1", "-o", str(tmp_path), env=env)
    assert result.returncode == 0, result.stderr
    assert time.monotonic() - started < 20
    assert not any(is_running(pid) for pid in bridge_pids(state))


def test_help_mentions_ground_truth(fake_env):
    _, _, env = fake_env
    out = run("--help", env=env).stdout
    assert "--ground-truth" in out and "--gt-world" in out and "/sim/ground_truth" in out
