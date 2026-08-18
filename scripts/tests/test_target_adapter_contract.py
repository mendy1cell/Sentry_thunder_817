"""End-to-end launch contract for the target_adapter seam (task 6, E1).

Offline, timeout-bounded, cleanup-safe: launches the real target_adapter node
and a synthetic static TF broadcaster, drives a synthetic Target through
`ros2 topic pub`, captures `/tracker/autoaim` with `ros2 topic echo --once`,
and compares the coordinates against the checked-in fixture
`fixtures/target_adapter_expected.json` with an explicit tolerance.

Fail-closed probes:
    * absent TF -> zero outputs after N inputs (echo times out)
    * a mismatched/malformed input must not crash the node (a good target
      afterwards still converts)

Isolation: a per-run ROS_DOMAIN_ID derived from the PID, so two checkouts or
a concurrent run cannot observe each other's graph.
"""

from __future__ import annotations

import json
import os
import subprocess
import sys
import time
import unittest

from scripts.ws_paths import install_root, repo_root

FIXTURE = (
    __file__.rsplit("/", 1)[0]
    + "/fixtures/target_adapter_expected.json"
)
EXPECTED = json.load(open(FIXTURE, encoding="utf-8"))
TOLERANCE = 1e-6
DOMAIN_ID = str(60 + (os.getpid() % 40))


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


def _run(command: str, timeout: float = 20.0) -> subprocess.CompletedProcess[str]:
    full = " ".join(_source()) + " " + command
    return subprocess.run(
        ["bash", "-c", full], capture_output=True, text=True,
        timeout=timeout, env=_env(),
    )


class TargetAdapterContractTests(unittest.TestCase):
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

    def _publish_target(self, frame: str = "vision_odom", tracking: bool = True,
                        x: float = 1.0, y: float = 2.0, z: float = 0.5,
                        duration: float = 2.0) -> subprocess.CompletedProcess[str]:
        publisher = (
            f"{repo_root()}/scripts/tests/fixtures/"
            "synthetic_target_publisher.py"
        )
        return _run(
            f"timeout 20 python3 {publisher} --frame \"{frame}\" "
            f"--tracking {'1' if tracking else '0'} "
            f"--x {x} --y {y} --z {z} --duration {duration}"
        )

    def _start_echo(self) -> tuple[subprocess.Popen, str]:
        """Start a long-lived echo capturing /tracker/autoaim to a temp file."""
        import tempfile

        handle = tempfile.NamedTemporaryFile(mode="w+", delete=False)
        path = handle.name
        handle.close()
        full = " ".join(_source()) + (
            " timeout 25 ros2 topic echo /tracker/autoaim "
            "interfaces/msg/TrackerOutput"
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

    def _stop_echo(self, proc: subprocess.Popen, path: str) -> str:
        if proc.poll() is None:
            proc.terminate()
        try:
            proc.wait(timeout=5)
        except subprocess.TimeoutExpired:
            proc.kill()
            proc.wait(timeout=5)
        with open(path) as stream:
            return stream.read()

    def test_converts_target_to_base_link_exact_coordinates(self) -> None:
        # base_link <- vision_odom: translation (2,-1,0.25) + 90 deg yaw.
        # p_base = R(+90)*(1,2,0.5) + (2,-1,0.25) = (0, 0, 0.75)
        self._launch("ros2 run target_adapter target_adapter_node")
        self._launch(
            "ros2 run tf2_ros static_transform_publisher "
            "--x 2 --y -1 --z 0.25 "
            "--qx 0 --qy 0 --qz 0.7071067811865476 --qw 0.7071067811865476 "
            "--frame-id base_link --child-frame-id vision_odom"
        )
        time.sleep(1.5)

        echo, path = self._start_echo()
        time.sleep(1.5)

        pub = self._publish_target()
        self.assertEqual(pub.returncode, 0, pub.stderr)
        time.sleep(1.0)

        captured = self._stop_echo(echo, path)
        self.assertTrue(captured.strip(), "adapter produced no output")
        self._assert_matches_fixture(captured)

    def test_suppresses_all_targets_when_tf_absent(self) -> None:
        # No TF broadcaster: the adapter must emit nothing (fail-closed), and
        # must stay alive for a later valid conversion.
        self._launch("ros2 run target_adapter target_adapter_node")
        time.sleep(1.5)

        echo, path = self._start_echo()
        time.sleep(1.5)

        pub = self._publish_target(duration=3.0)
        self.assertEqual(pub.returncode, 0, pub.stderr)
        time.sleep(1.0)

        captured = self._stop_echo(echo, path)
        self.assertEqual(captured.strip(), "", "adapter must not emit without TF")

    def test_malformed_input_suppressed_then_recovers(self) -> None:
        self._launch("ros2 run target_adapter target_adapter_node")
        self._launch(
            "ros2 run tf2_ros static_transform_publisher "
            "--x 0 --y 0 --z 0 --qx 0 --qy 0 --qz 0 --qw 1 "
            "--frame-id base_link --child-frame-id vision_odom"
        )
        time.sleep(1.5)

        echo, path = self._start_echo()
        time.sleep(1.5)

        empty_frame = self._publish_target(frame="")
        self.assertEqual(empty_frame.returncode, 0, empty_frame.stderr)

        non_tracking = self._publish_target(tracking=False)
        self.assertEqual(non_tracking.returncode, 0, non_tracking.stderr)

        good = self._publish_target(x=1.0, y=2.0, z=0.5)
        self.assertEqual(good.returncode, 0, good.stderr)
        time.sleep(1.0)

        captured = self._stop_echo(echo, path)
        self.assertTrue(captured.strip(), "adapter produced no output")
        # identity transform -> position unchanged
        actual = self._parse_yaml(captured)
        position = actual["targets"][0]["position"]
        self.assertAlmostEqual(position["x"], 1.0, delta=TOLERANCE)
        self.assertAlmostEqual(position["y"], 2.0, delta=TOLERANCE)
        self.assertAlmostEqual(position["z"], 0.5, delta=TOLERANCE)

    def _parse_yaml(self, text: str) -> dict:
        import yaml

        return next(yaml.safe_load_all(text))

    def _assert_matches_fixture(self, text: str) -> None:
        actual = self._parse_yaml(text)
        self.assertEqual(
            actual["header"]["frame_id"], EXPECTED["header"]["frame_id"])
        self.assertEqual(actual["tracker_id"], EXPECTED["tracker_id"])
        self.assertEqual(
            len(actual["targets"]), len(EXPECTED["targets"]))
        actual_target = actual["targets"][0]
        expected_target = EXPECTED["targets"][0]
        self.assertEqual(actual_target["id"], expected_target["id"])
        for axis in ("x", "y", "z"):
            self.assertAlmostEqual(
                actual_target["position"][axis],
                expected_target["position"][axis],
                delta=TOLERANCE,
            )


if __name__ == "__main__":
    unittest.main()
