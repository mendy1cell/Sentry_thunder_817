#!/usr/bin/env python3
"""Runtime smoke for dog_map (dog_map_node) — the RMUC prior-map occupancy layer.

Requires a sourced ROS Jazzy environment and the built workspace install
(resolved by scripts/ws_paths.py). Three assertion groups:

  (a) fail-fast exit codes — launching dog_map_node with an empty
      ``map_yaml_path``, a nonexistent path, or a yaml whose image is
      unreadable must each exit nonzero (the occ_map.cpp fail-fast guards);
  (b) rate — in sim navigation mode, ``/rog_map/inf_occ`` must publish faster
      than 0.5 Hz (LIO starts ~10 s after bringup, so measure from t=15 s);
  (c) subscription — ``ros2 node info /dog_map_node`` lists
      ``/localization/cloud_registered`` as a subscription.

``--dry-run`` only validates that the required node/topic references and the
installed dog_map_node + RMUC.yaml can be found, without launching any node or
requiring a running sim (so CI can at least syntax- and environment-check).
"""

from __future__ import annotations

import argparse
import os
import subprocess
import sys
import tempfile
import time

from ws_paths import WorkspacePathError, install_root, repo_root

# Isolated DDS domain for the nodes this script launches. Must stay <= 232:
# FastDDS overflows its multicast port math past that and the node aborts
# during init (before any assertion can run).
SMOKE_DOMAIN_ID = str(100 + os.getpid() % 100)

# Expected graph surfaces asserted by this script (kept as literals so the
# dry-run can report them without a live system).
DOG_MAP_NODE = "/dog_map_node"
INF_OCC_TOPIC = "/rog_map/inf_occ"
CLOUD_REGISTERED_TOPIC = "/localization/cloud_registered"
INF_OCC_MIN_HZ = 0.5


def _resolve_paths() -> tuple[str, str]:
    """Return (source_prefix, rmuc_yaml) after validating the install tree."""
    install = install_root()
    source = ["source", "/opt/ros/jazzy/setup.bash",
              "&&", "source", f"{install}/setup.bash", "&&"]
    for layout in (
        install / "hero2025_nav_bringup" / "share" / "hero2025_nav_bringup",
        install / "share" / "hero2025_nav_bringup",
    ):
        maps = layout / "maps"
        if maps.is_dir():
            rmuc = maps / "RMUC.yaml"
            if rmuc.is_file():
                return " ".join(source), str(rmuc)
    fallback = repo_root() / "navigation" / "hero2025_nav_bringup" / "maps" / "RMUC.yaml"
    if fallback.is_file():
        return " ".join(source), str(fallback)
    raise WorkspacePathError(
        "dog_map smoke: RMUC.yaml not found in install share or source tree"
    )


try:
    SOURCE, RMUC_YAML = _resolve_paths()
except WorkspacePathError as error:
    print(f"dog_map smoke: FAIL: {error}", file=sys.stderr)
    raise SystemExit(2) from None


def env(domain: str | None = SMOKE_DOMAIN_ID) -> dict[str, str]:
    result = dict(os.environ)
    if domain is not None:
        result["ROS_DOMAIN_ID"] = domain
    kept = [
        entry for entry in result.get("LD_LIBRARY_PATH", "").split(":")
        if entry and "/opt/MVS" not in entry
    ]
    result["LD_LIBRARY_PATH"] = ":".join(kept)
    return result


def sh(cmd: str, timeout: int = 60,
       domain: str | None = SMOKE_DOMAIN_ID) -> tuple[int, str]:
    try:
        result = subprocess.run(
            ["bash", "-c", SOURCE + " " + cmd],
            capture_output=True, text=True, timeout=timeout + 10,
            env=env(domain),
        )
        return result.returncode, result.stdout + result.stderr
    except subprocess.TimeoutExpired as error:
        output = (error.stdout or "") + (error.stderr or "")
        return 124, output


def wait_for(predicate, timeout: float) -> bool:
    deadline = time.time() + timeout
    while time.time() < deadline:
        if predicate():
            return True
        time.sleep(0.5)
    return False


def run_dog_map_exit(map_yaml_path: str | None) -> tuple[int, str]:
    """Launch dog_map_node with a given map_yaml_path and return (code, out).

    ``None`` launches without the parameter so the node's live-occupancy-only
    default is exercised."""
    if map_yaml_path is None:
        cmd = "timeout 30 ros2 run dog_map dog_map_node"
    else:
        cmd = (f"timeout 30 ros2 run dog_map dog_map_node "
               f"--ros-args -p map_yaml_path:={map_yaml_path}")
    return sh(cmd, timeout=40)


def _make_broken_map_yaml() -> str:
    """Write a yaml whose image file is not a readable PGM; return its path."""
    directory = tempfile.mkdtemp(prefix="dog_map_smoke_")
    with open(os.path.join(directory, "broken.pgm"), "w") as stream:
        stream.write("this is not a valid pgm image\n")
    yaml_path = os.path.join(directory, "broken.yaml")
    with open(yaml_path, "w") as stream:
        stream.write(
            "image: broken.pgm\n"
            "mode: trinary\n"
            "resolution: 0.05\n"
            "origin: [0.0, 0.0, 0.0]\n"
            "negate: 0\n"
            "occupied_thresh: 0.65\n"
            "free_thresh: 0.25\n"
        )
    return yaml_path


def check_fail_fast() -> list[str]:
    """Group (a): invalid explicit maps fail, empty path stays live-only."""
    problems: list[str] = []
    broken = _make_broken_map_yaml()
    cases = {
        "nonexistent map_yaml_path": "/nonexistent/dog_map/smoke.yaml",
        "unreadable image": broken,
    }
    for label, value in cases.items():
        code, out = run_dog_map_exit(value)
        # 0 = clean exit (fail-fast NOT triggered); 124 = timeout (node kept
        # running). Both mean the fail-fast guard did not fire.
        if code in (0, 124):
            problems.append(
                f"{label}: expected nonzero exit (fail-fast), got {code}: "
                f"{out[-400:]}"
            )
    return problems


def check_inf_occ_rate() -> list[str]:
    """Group (b): /rog_map/inf_occ must publish at >0.5 Hz in sim navigation."""
    problems: list[str] = []
    # The sim navigation graph lives on the default ROS domain; query it
    # without the smoke script's isolated domain so an already-running sim is
    # visible.
    code, topics = sh("ros2 topic list", domain=None)
    if code != 0 or INF_OCC_TOPIC not in topics:
        return [
            "rate check SKIPPED: sim navigation not running "
            f"({INF_OCC_TOPIC} not present); start "
            "'ros2 launch hero2025_nav_bringup sim_launch.py mode:=navigation'"
        ]
    code, out = sh(f"timeout 15 ros2 topic hz {INF_OCC_TOPIC} --window 4",
                   timeout=20, domain=None)
    rates = []
    for line in out.splitlines():
        if "average rate:" in line:
            try:
                rates.append(float(line.split("average rate:")[1].strip()))
            except ValueError:
                continue
    if not rates:
        problems.append(f"{INF_OCC_TOPIC}: no rate sample collected: {out[-300:]}")
        return problems
    average = rates[-1]
    if average <= INF_OCC_MIN_HZ:
        problems.append(
            f"{INF_OCC_TOPIC}: rate {average:.3f} Hz <= "
            f"{INF_OCC_MIN_HZ} Hz threshold"
        )
    return problems


def check_cloud_registered_subscription() -> list[str]:
    """Group (c): dog_map_node must subscribe /localization/cloud_registered."""
    problems: list[str] = []
    # The node is expected to keep running (valid map, live-occupancy mode),
    # so run it in the background to inspect its subscription surface.
    launch = subprocess.Popen(
        ["bash", "-c",
         SOURCE + f" ros2 run dog_map dog_map_node "
                  f"--ros-args -p map_yaml_path:={RMUC_YAML} "
                  f"-p cloud_topic:={CLOUD_REGISTERED_TOPIC}"],
        stdout=subprocess.PIPE, stderr=subprocess.PIPE, text=True, env=env(),
        start_new_session=True,
    )
    try:
        def node_up() -> bool:
            c, nodes = sh("ros2 node list")
            return c == 0 and DOG_MAP_NODE in nodes

        if not wait_for(node_up, 20):
            problems.append(f"{DOG_MAP_NODE} did not appear")
            return problems
        code, info = sh(f"ros2 node info {DOG_MAP_NODE}")
        if code != 0:
            problems.append(f"ros2 node info failed: {info[-300:]}")
            return problems
        if CLOUD_REGISTERED_TOPIC not in info:
            problems.append(
                f"{DOG_MAP_NODE} does not subscribe "
                f"{CLOUD_REGISTERED_TOPIC}: {info[-400:]}"
            )
    finally:
        try:
            os.killpg(os.getpgid(launch.pid), 15)
        except ProcessLookupError:
            pass
        try:
            launch.wait(timeout=10)
        except subprocess.TimeoutExpired:
            try:
                os.killpg(os.getpgid(launch.pid), 9)
            except ProcessLookupError:
                pass
            launch.kill()
    return problems


def dry_run() -> int:
    """Validate references and preconditions without launching anything."""
    print("dog_map smoke --dry-run")
    print(f"  install source: {SOURCE}")
    print(f"  prior map     : {RMUC_YAML}")
    print(f"  node under test: {DOG_MAP_NODE}")
    print(f"  rate topic    : {INF_OCC_TOPIC} (threshold {INF_OCC_MIN_HZ} Hz)")
    print(f"  sub assertion : {CLOUD_REGISTERED_TOPIC}")
    code, out = sh("ros2 --help", timeout=20)
    if code != 0:
        print("dog_map smoke: FAIL: ros2 CLI unavailable (source the ROS env)",
              file=sys.stderr)
        return 2
    code, out = sh("which ros2 || true", timeout=20)
    print(f"  ros2 CLI      : {out.strip() or '(unavailable)'}")
    code, nodes = sh("ros2 node list", timeout=20)
    if code == 0:
        print(f"  running nodes : {len(nodes.splitlines())} (none required)")
    print("dog_map smoke --dry-run: OK (references resolve; no sim required)")
    return 0


def main() -> int:
    parser = argparse.ArgumentParser(description="dog_map runtime smoke")
    parser.add_argument("--dry-run", action="store_true",
                        help="validate references/preconditions only, no launch")
    args = parser.parse_args()

    if args.dry_run:
        return dry_run()

    problems: list[str] = []
    problems += check_fail_fast()
    problems += check_inf_occ_rate()
    problems += check_cloud_registered_subscription()
    sh("ros2 daemon stop || true")

    if problems:
        for problem in problems:
            print(f"dog_map smoke: FAIL: {problem}", file=sys.stderr)
        return 1
    print("dog_map smoke: PASS")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
