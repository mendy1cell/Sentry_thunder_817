"""Field-level fixture contract for the referee single-track (task 5, C1).

Offline, timeout-bounded, cleanup-safe: launches the real ``referee_adapter``
node from decision/bt, drives the three canonical rm_decision_interfaces
referee topics (the exact topics the bridge publishes on PTY uplink) through
``ros2 topic pub``, captures ``/refree_msg`` with a streaming
``ros2 topic echo``, and asserts the frozen ``serial_interfaces/msg/Refree``
field mapping the behavior-tree blackboard consumes:

    * game_status  -> competition_stage / stage_time
    * robot_status -> robot_id / current_hp / team_color side selection
    * all_robot_hp -> friend_* / enemy_outpost_hp / enemy_base_hp, taken from
      the blue or red side of the packet depending on team_color
    * static parameters -> competition_type / dart_target /
      energy_mechanism_available / max_hp

Also asserts the adapter is the sole ``/refree_msg`` publisher on its graph
(single referee track).

Isolation: a per-run ROS_DOMAIN_ID derived from the PID (disjoint band from
test_target_adapter_contract), so two checkouts or a concurrent run cannot
observe each other's graph.
"""

from __future__ import annotations

import os
import subprocess
import time
import unittest

import yaml

from scripts.ws_paths import install_root

DOMAIN_ID = str(20 + (os.getpid() % 30))

ADAPTER_PARAMS = (
    "-p competition_type:=2 -p rune_available:=1 -p dart_target:=3 "
    "-p max_hp:=600"
)

ALL_ROBOT_HP_BLUE_VIEW = {
    "red_1_robot_hp": 211, "red_2_robot_hp": 218, "red_3_robot_hp": 226,
    "red_4_robot_hp": 234, "red_5_robot_hp": 0, "red_7_robot_hp": 242,
    "red_outpost_hp": 333, "red_base_hp": 444,
    "blue_1_robot_hp": 111, "blue_2_robot_hp": 118, "blue_3_robot_hp": 126,
    "blue_4_robot_hp": 134, "blue_5_robot_hp": 0, "blue_7_robot_hp": 142,
    "blue_outpost_hp": 555, "blue_base_hp": 666,
}

BLUE_EXPECTED = {
    "competition_type": 2,
    "dart_target": 3,
    "energy_mechanism_available": 1,
    "max_hp": 600,
    "competition_stage": 4,
    "stage_time": 123,
    "robot_id": 103,
    "current_hp": 400,
    "friend_hero": 111,
    "friend_engineer": 118,
    "friend_infantry3": 126,
    "friend_infantry4": 134,
    "friend_sentry": 142,
    "friend_outpost": 555,
    "friend_base": 666,
    "enemy_outpost_hp": 333,
    "enemy_base_hp": 444,
}

RED_EXPECTED = {
    "robot_id": 3,
    "current_hp": 350,
    "friend_hero": 211,
    "friend_engineer": 218,
    "friend_infantry3": 226,
    "friend_infantry4": 234,
    "friend_sentry": 242,
    "friend_outpost": 333,
    "friend_base": 444,
    "enemy_outpost_hp": 555,
    "enemy_base_hp": 666,
}


def _env() -> dict[str, str]:
    result = dict(os.environ)
    result["ROS_DOMAIN_ID"] = DOMAIN_ID
    kept = [
        entry for entry in result.get("LD_LIBRARY_PATH", "").split(":")
        if entry and "/opt/MVS" not in entry
    ]
    result["LD_LIBRARY_PATH"] = ":".join(kept)
    return result


def _source() -> list[str]:
    return ["source", "/opt/ros/jazzy/setup.bash", "&&",
            "source", f"{install_root()}/setup.bash", "&&"]


def _run(command: str, timeout: float = 30.0) -> subprocess.CompletedProcess[str]:
    full = " ".join(_source()) + " " + command
    return subprocess.run(
        ["bash", "-c", full], capture_output=True, text=True,
        timeout=timeout, env=_env(),
    )


def _hp_yaml(mapping: dict) -> str:
    joined = ", ".join(f"{name}: {value}" for name, value in mapping.items())
    return "'{" + joined + "}'"


class RefereeAdapterContractTests(unittest.TestCase):
    def setUp(self) -> None:
        self.procs: list[subprocess.Popen] = []
        self._echo_streams: list = []
        _run("ros2 daemon stop || true")

    def tearDown(self) -> None:
        import signal

        for proc in self.procs:
            if proc.poll() is None:
                try:
                    os.killpg(os.getpgid(proc.pid), signal.SIGKILL)
                except (ProcessLookupError, PermissionError):
                    proc.kill()
                proc.wait(timeout=5)
        for stream in self._echo_streams:
            stream.close()
        time.sleep(1.0)
        _run("ros2 daemon stop || true")

    def _launch(self, command: str) -> subprocess.Popen:
        full = " ".join(_source()) + " " + command
        proc = subprocess.Popen(
            ["bash", "-c", full], stdout=subprocess.DEVNULL,
            stderr=subprocess.DEVNULL, text=True, env=_env(),
            start_new_session=True,
        )
        self.procs.append(proc)
        return proc

    def _start_echo(self) -> tuple[subprocess.Popen, str]:
        """Start a long-lived echo capturing /refree_msg to a temp file."""
        import tempfile

        handle = tempfile.NamedTemporaryFile(mode="w+", delete=False)
        path = handle.name
        handle.close()
        full = " ".join(_source()) + (
            " timeout 40 ros2 topic echo /refree_msg "
            "serial_interfaces/msg/Refree"
        )
        stream = open(path, "w")
        self._echo_streams.append(stream)
        proc = subprocess.Popen(
            ["bash", "-c", full], stdout=stream,
            stderr=subprocess.DEVNULL, text=True, env=_env(),
            start_new_session=True,
        )
        self.procs.append(proc)
        return proc, path

    def _stop_echo(self, proc: subprocess.Popen, path: str) -> list[dict]:
        if proc.poll() is None:
            proc.terminate()
        try:
            proc.wait(timeout=5)
        except subprocess.TimeoutExpired:
            proc.kill()
            proc.wait(timeout=5)
        with open(path) as stream:
            return [doc for doc in yaml.safe_load_all(stream) if doc]

    def _publish_sequence(self, robot_status: str) -> None:
        """Publish the three referee inputs; all_robot_hp lands last so the
        final adapter output carries the complete merged state."""
        game = _run(
            "timeout 20 ros2 topic pub --once /game_status "
            "rm_decision_interfaces/msg/GameStatus "
            "'{game_progress: 4, stage_remain_time: 123}'"
        )
        self.assertEqual(game.returncode, 0, game.stderr)
        robot = _run(
            "timeout 20 ros2 topic pub --once /robot_status "
            "rm_decision_interfaces/msg/RobotStatus "
            f"'{robot_status}'"
        )
        self.assertEqual(robot.returncode, 0, robot.stderr)
        hp = _run(
            "timeout 20 ros2 topic pub --once /all_robot_hp "
            "rm_decision_interfaces/msg/AllRobotHP "
            f"{_hp_yaml(ALL_ROBOT_HP_BLUE_VIEW)}"
        )
        self.assertEqual(hp.returncode, 0, hp.stderr)

    def _drive_adapter(self, robot_status: str) -> dict:
        self._launch(f"ros2 run bt referee_adapter --ros-args {ADAPTER_PARAMS}")
        time.sleep(2.0)
        echo, path = self._start_echo()
        time.sleep(1.5)
        self._publish_sequence(robot_status)
        time.sleep(1.0)
        documents = self._stop_echo(echo, path)
        self.assertTrue(documents, "referee adapter produced no refree_msg output")
        return documents[-1]

    def test_blue_team_referee_fields_reach_blackboard_message(self) -> None:
        message = self._drive_adapter(
            "{robot_id: 103, current_hp: 400, shooter_heat: 45, "
            "team_color: true, is_attacked: false}"
        )
        for field, expected in BLUE_EXPECTED.items():
            with self.subTest(field=field):
                self.assertEqual(message[field], expected, str(message))

    def test_red_team_referee_fields_select_red_side(self) -> None:
        message = self._drive_adapter(
            "{robot_id: 3, current_hp: 350, shooter_heat: 10, "
            "team_color: false, is_attacked: false}"
        )
        for field, expected in RED_EXPECTED.items():
            with self.subTest(field=field):
                self.assertEqual(message[field], expected, str(message))

    def test_adapter_is_sole_refree_msg_publisher(self) -> None:
        self._launch(f"ros2 run bt referee_adapter --ros-args {ADAPTER_PARAMS}")
        time.sleep(2.5)
        info = _run("ros2 topic info /refree_msg")
        self.assertEqual(info.returncode, 0, info.stderr)
        self.assertIn("Publisher count: 1", info.stdout, info.stdout)


if __name__ == "__main__":
    unittest.main()
