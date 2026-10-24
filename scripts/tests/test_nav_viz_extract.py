"""bag -> RunData -> HTML on a small synthetic sqlite3 bag, and the nav_report CLI.

The bag tests skip cleanly when rosbag2_py/rclpy are not importable (ROS not
sourced); the CLI error-path and --from-json tests never need ROS.
"""

from __future__ import annotations

import json
import subprocess
import sys
from pathlib import Path

import pytest

import nav_viz_support as support
from nav_viz import model as m
from nav_viz.render import render_html

SCRIPTS_DIR = Path(__file__).resolve().parents[1]
NAV_REPORT = SCRIPTS_DIR / "nav_report.py"
RMUL_DIR = SCRIPTS_DIR.parent / "navigation" / "hero2025_nav_bringup" / "maps"

needs_ros = pytest.mark.skipif(not support.ros_available(), reason="rosbag2_py/rclpy not importable (ROS 2 not sourced)")


def run_cli(*args: str, timeout: float = 120) -> subprocess.CompletedProcess[str]:
    return subprocess.run([sys.executable, str(NAV_REPORT), *args], capture_output=True, text=True,
                          timeout=timeout, check=False)


@pytest.fixture(scope="module")
def bag(tmp_path_factory):
    if not support.ros_available():
        pytest.skip("rosbag2_py/rclpy not importable")
    path = tmp_path_factory.mktemp("navbag") / "bag"
    expected = support.write_synthetic_bag(path)
    return path, expected


@needs_ros
def test_extract_matches_hand_computed_values(bag):
    from nav_viz.extract import extract_run

    path, expected = bag
    run = extract_run(str(path))
    s = m.summarize(run)
    assert s["duration_s"] == pytest.approx(20.0)
    assert s["distance_m"] == pytest.approx(expected["distance_m"], abs=0.1)
    assert s["mean_speed_mps"] == pytest.approx(0.5) and s["max_speed_mps"] == pytest.approx(0.5)
    assert s["max_map_odom_jump_m"] == pytest.approx(expected["max_jump_m"])
    assert (s["goals_total"], s["goals_succeeded"]) == (1, 1)
    assert run.goals[0].plan == [(1.0, 0.125), (4.0, 0.5), (8.0, 1.0)]
    assert (run.goals[0].x, run.goals[0].y) == (8.0, 1.0)
    assert 88.0 < s["pose_trusted_percent"] < 91.0  # 17.5 s trusted of 19.5 s covered
    assert s["state_transitions"] == 2
    assert s["global_reloc_accepted"] == 1
    assert (s["gicp_accepted"], s["gicp_rejected"]) == (1, 1)  # the other node's line is ignored
    assert run.cmd_topic == "/control/nav_cmd_vel"
    assert run.yaw_cmd[0][1] == pytest.approx(0.1)
    assert "/tf" in s["sources_present"] and "/tf_static" in s["sources_missing"]
    assert any(e.kind == "global_reloc" and (e.x, e.y) == (5.0, 0.5) for e in run.events)
    assert [r.state for r in run.states] == ["NORMAL", "SUSPECT", "NORMAL"]
    # map frame position = odom + map->odom, so after t=10 the offset of 0.5 m shows up
    late = [p for p in run.path if p.t - run.t0 > 15]
    assert all(p.x == pytest.approx(p.ox + 0.5) for p in late)


@needs_ros
def test_extract_then_render_escapes_log_text(bag):
    from nav_viz.extract import extract_run

    path, _ = bag
    out = render_html(extract_run(str(path)))
    assert "<script>alert(1)" not in out
    assert "&lt;script&gt;alert(1)&lt;/script&gt;" in out
    assert out.lower().count("<script") == 2
    assert "http://" not in out and "https://" not in out
    for sid in ("sec-summary", "sec-trajectory", "sec-timelines", "sec-events", "sec-footer"):
        assert f'id="{sid}"' in out


@needs_ros
def test_extract_rejects_missing_and_corrupt_bags(tmp_path):
    from nav_viz.extract import ExtractError, extract_run

    with pytest.raises(ExtractError):
        extract_run(str(tmp_path / "nope"))
    broken = tmp_path / "broken"
    broken.mkdir()
    (broken / "metadata.yaml").write_text("not: [valid")
    with pytest.raises(ExtractError):
        extract_run(str(broken))


@needs_ros
def test_cli_end_to_end(bag, tmp_path):
    path, _ = bag
    out = tmp_path / "out" / "report.html"
    run_json = tmp_path / "run.json"
    yaml = tmp_path / "rmul_2027.yaml"
    for name in ("rmul_2027.yaml", "rmul_2027.pgm"):
        if (RMUL_DIR / name).exists():
            (tmp_path / name).write_bytes((RMUL_DIR / name).read_bytes())
    args = [str(path), "-o", str(out), "--json-out", str(run_json), "--title", "My <b>run</b>"]
    if yaml.exists():
        args += ["--map", str(yaml)]
    result = run_cli(*args)
    assert result.returncode == 0, result.stderr
    html_text = out.read_text(encoding="utf-8")
    assert "My &lt;b&gt;run&lt;/b&gt;" in html_text and "<b>run</b>" not in html_text
    summary = json.loads((tmp_path / "out" / "report.summary.json").read_text())
    assert summary["goals_succeeded"] == 1 and summary["distance_m"] == pytest.approx(10.0, abs=0.1)
    data = json.loads(run_json.read_text())
    assert data["schema"] == 1 and data["path"]

    # --from-json re-renders the same run without importing ROS
    again = tmp_path / "again.html"
    probe = (
        "import sys; sys.path.insert(0, %r); import nav_report; "
        "rc = nav_report.main(['--from-json', %r, '-o', %r]); "
        "bad = [n for n in ('rosbag2_py', 'rclpy', 'nav_viz.extract') if n in sys.modules]; "
        "sys.exit(rc or (3 if bad else 0))" % (str(SCRIPTS_DIR), str(run_json), str(again)))
    result = subprocess.run([sys.executable, "-c", probe], capture_output=True, text=True, timeout=120, check=False)
    assert result.returncode == 0, result.stderr + result.stdout
    assert json.loads((tmp_path / "again.summary.json").read_text()) == summary
    assert "My &lt;b&gt;run&lt;/b&gt;" in again.read_text(encoding="utf-8")


def test_cli_missing_bag_exits_2_with_clean_message(tmp_path):
    result = run_cli(str(tmp_path / "does_not_exist"))
    assert result.returncode == 2
    assert result.stderr.startswith("nav report: FAIL:") and "does not exist" in result.stderr
    assert "Traceback" not in result.stderr and result.stdout == ""


def test_cli_bag_is_a_file_exits_2(tmp_path):
    f = tmp_path / "file.txt"
    f.write_text("x")
    assert run_cli(str(f)).returncode == 2


def test_cli_no_arguments_and_bad_json_exit_2(tmp_path):
    result = run_cli()
    assert result.returncode == 2 and "BAG_DIR is required" in result.stderr
    bad = tmp_path / "bad.json"
    bad.write_text("{not json")
    result = run_cli("--from-json", str(bad), "-o", str(tmp_path / "x.html"))
    assert result.returncode == 2 and "Traceback" not in result.stderr
    assert not (tmp_path / "x.html").exists()
    bad.write_text(json.dumps({"schema": 99}))
    assert run_cli("--from-json", str(bad), "-o", str(tmp_path / "x.html")).returncode == 2


def test_cli_from_json_without_ros_and_missing_layers_never_fail(tmp_path):
    run_json = tmp_path / "sim.json"
    run_json.write_text(json.dumps(support.synthetic_run(duration=10.0).to_dict()))
    out = tmp_path / "r.html"
    result = run_cli("--from-json", str(run_json), "-o", str(out), "--map", str(tmp_path / "nope.yaml"),
                     "--prior-pcd", str(tmp_path / "nope.pcd"), "--max-plot-points", "300")
    assert result.returncode == 0, result.stderr
    assert "layer skipped" in result.stderr  # warned, not failed
    assert out.stat().st_size > 10_000
    summary = json.loads(out.with_suffix(".summary.json").read_text())
    assert summary["goals_total"] == 3
    # a bad max-plot-points is rejected cleanly
    assert run_cli("--from-json", str(run_json), "--max-plot-points", "3", "-o", str(out)).returncode == 2


def test_cli_help_lists_the_documented_options():
    result = run_cli("--help")
    assert result.returncode == 0
    for option in ("-o", "--map", "--prior-pcd", "--json-out", "--from-json", "--title", "--max-plot-points"):
        assert option in result.stdout


needs_nav2 = pytest.mark.skipif(not (support.ros_available() and support.nav2_available()),
                                reason="rosbag2_py/rclpy/nav2_msgs not importable")


@pytest.fixture(scope="module")
def real_like_bag(tmp_path_factory):
    if not (support.ros_available() and support.nav2_available()):
        pytest.skip("rosbag2_py/rclpy/nav2_msgs not importable")
    path = tmp_path_factory.mktemp("navbag_action") / "bag"
    support.write_synthetic_bag(path, goal_pose=False, feedback=True)
    return path


@needs_nav2
def test_extract_action_only_bag_uses_planned_goal_and_feedback(real_like_bag):
    from nav_viz.extract import extract_run

    run = extract_run(str(real_like_bag))
    assert len(run.goals) == 1 and "/goal_pose" in [t for t, n in run.sources.items() if n == 0]
    g = run.goals[0]
    assert (g.x, g.y, g.pos_source, g.result) == (8.0, 1.0, "plan", "SUCCEEDED")  # last pose of the /plan
    assert g.plan[0] == (1.0, 0.125) and g.plan[-1] == (8.0, 1.0)
    assert g.uuid == bytes(range(16)).hex()
    # nav2 feedback: the initial 0.0 is dropped, thinned to >= 0.1 s, all attached to goal 1
    assert run.goal_distance and all(index == 1 for _, _, index in run.goal_distance)
    assert run.goal_distance[0][1] == pytest.approx(8.0 - 0.05, abs=0.06)
    assert all(b[0] - a[0] >= 0.1 - 1e-9 for a, b in zip(run.goal_distance, run.goal_distance[1:]))
    assert any("planned goal" in n for n in run.notes)
    out = render_html(run)
    assert out.count('class="goal-num') == 1 and "nav2 feedback" in out and "0 from /goal_pose, 1 planned goals" in out


@needs_nav2
def test_extract_prefers_goal_pose_when_present(tmp_path):
    from nav_viz.extract import extract_run

    path = tmp_path / "bag"
    support.write_synthetic_bag(path, goal_pose=True, feedback=True)
    run = extract_run(str(path))
    assert (run.goals[0].x, run.goals[0].y, run.goals[0].pos_source) == (8.0, 1.0, "goal_pose")
    assert run.goal_distance  # feedback still attaches through the action uuid


@needs_ros
def test_extract_reports_jump_time(bag):
    from nav_viz.extract import extract_run

    path, expected = bag
    summary = m.summarize(extract_run(str(path)))
    assert summary["max_map_odom_jump_at_s"] == pytest.approx(expected["max_jump_at_s"], abs=0.11)
