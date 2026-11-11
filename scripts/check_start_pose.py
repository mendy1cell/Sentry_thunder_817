#!/usr/bin/env python3
"""Where is the car relative to the map right now, and how must it be turned to match the mapping start?

The relocalization map frame is the LIO frame of the mapping run: its origin and +x axis are the pose (and heading) of the
car when the mapping LIO was launched. Every launch starts a new LIO frame at the car's current pose, so if the car is not
put back on the mapping mark with the mapping heading, the initial alignment is wrong. Run this with the stack up and the
car standing still; it matches a few seconds of the live cloud against the prior map (no relocalization node needed) and
prints the heading and position of the car in the map and what to do.

    python3 scripts/check_start_pose.py --map ~/maps/current/prior.pcd [--seconds 6]

Needs /localization/cloud_registered, i.e. the LIO running (mode:=hardware_smoke ... lidar_driver:=true, relocalization:=none).
"""
from __future__ import annotations

import argparse
import math
import sys
from pathlib import Path

import numpy as np

Z_LO, Z_HI = 0.25, 1.5  # wall-height band (m)
RES = 0.05
HALF = 10.0
N = int(2 * HALF / RES)


def load_pcd_xy(path: Path) -> np.ndarray:
    """x, y of the points of a binary PCD (fields x y z float32) inside the wall-height band."""
    with open(path, "rb") as f:
        header = []
        while True:
            line = f.readline()
            header.append(line)
            if line.startswith(b"DATA"):
                break
        text = b"".join(header).decode(errors="ignore")
        if "DATA binary" not in text:
            raise SystemExit(f"{path}: only binary PCD files are supported")
        fields = next(l for l in text.splitlines() if l.startswith("FIELDS")).split()[1:]
        sizes = [int(v) for v in next(l for l in text.splitlines() if l.startswith("SIZE")).split()[1:]]
        step = sum(sizes)
        raw = np.frombuffer(f.read(), dtype=np.uint8)
    raw = raw[: len(raw) // step * step].reshape(-1, step)
    off = {}
    o = 0
    for name, size in zip(fields, sizes):
        off[name] = o
        o += size
    cols = [raw[:, off[c]:off[c] + 4].copy().view(np.float32).ravel() for c in "xyz"]
    P = np.stack(cols, 1)
    P = P[np.isfinite(P).all(1) & (P[:, 2] > Z_LO) & (P[:, 2] < Z_HI)]
    return P[:, :2].astype(np.float64)


def occupancy(P: np.ndarray, centre: np.ndarray) -> np.ndarray:
    from scipy.ndimage import gaussian_filter

    i = np.floor((P[:, 0] - centre[0] + HALF) / RES).astype(int)
    j = np.floor((P[:, 1] - centre[1] + HALF) / RES).astype(int)
    ok = (i >= 0) & (i < N) & (j >= 0) & (j < N)
    G = np.zeros((N, N))
    np.add.at(G, (j[ok], i[ok]), 1.0)
    return gaussian_filter((G >= 2).astype(float), 1.5)


def best_shift(A: np.ndarray, B: np.ndarray, max_shift_m: float):
    C = np.fft.fftshift(np.fft.irfft2(np.fft.rfft2(A) * np.conj(np.fft.rfft2(B)), s=A.shape))
    c, m = N // 2, int(max_shift_m / RES)
    sub = C[c - m:c + m + 1, c - m:c + m + 1]
    jj, ii = np.unravel_index(np.argmax(sub), sub.shape)
    return ii - m, jj - m, sub.max()


def rotate(P: np.ndarray, yaw_deg: float, centre: np.ndarray) -> np.ndarray:
    a = math.radians(yaw_deg)
    c, s = math.cos(a), math.sin(a)
    Q = P - centre
    return np.stack([c * Q[:, 0] - s * Q[:, 1], s * Q[:, 0] + c * Q[:, 1]], 1) + centre


def register(prior: np.ndarray, live: np.ndarray, centre: np.ndarray, max_shift_m: float = 3.0):
    """Rotation (about `centre`, deg) and shift (m) that carry the live cloud onto the prior map, over the full circle.

    Returns (yaw_deg, dx, dy, score, runner_up_score) where runner_up is the best score at least 25 deg away from the best
    yaw (a ratio near 1 means the match is ambiguous)."""
    A = occupancy(prior, centre)
    na = np.sqrt((A * A).sum())

    def score(yaw):
        B = occupancy(rotate(live, yaw, centre), centre)
        di, dj, v = best_shift(A, B, max_shift_m)
        return v / (na * np.sqrt((B * B).sum()) + 1e-9), di * RES, dj * RES

    coarse = [(y, *score(y)) for y in np.arange(-180.0, 180.0, 3.0)]
    best = max(coarse, key=lambda r: r[1])
    far = [r for r in coarse if abs((r[0] - best[0] + 180.0) % 360.0 - 180.0) > 25.0]
    runner = max(far, key=lambda r: r[1])[1]
    fine = [(y, *score(y)) for y in np.arange(best[0] - 3.0, best[0] + 3.0 + 1e-9, 0.5)]
    y, v, dx, dy = max(fine, key=lambda r: r[1])
    return y, dx, dy, v, runner


def advice(yaw_deg: float, x: float, y: float, score: float, runner: float) -> str:
    """The text printed for the operator. yaw_deg: heading of the car in the map frame (0 = the mapping start heading)."""
    yaw = (yaw_deg + 180.0) % 360.0 - 180.0
    lines = [f"car heading in the map : {yaw:+.1f} deg  (0 = the heading the car had when the mapping was started; + = left/CCW)",
             f"car position in the map: x {x:+.2f} m, y {y:+.2f} m  ({math.hypot(x, y):.2f} m from the mapping start mark)",
             f"match score {score:.2f}, next best different heading {runner:.2f}"]
    if score < 0.35 or runner > 0.9 * score:
        lines.append("RESULT: not reliable (low score or two similar headings). Hold the car still, let the room be empty, and run again.")
        return "\n".join(lines)
    if abs(yaw) <= 8.0 and math.hypot(x, y) <= 0.7:
        lines.append("RESULT: OK. Heading and position match the mapping start; start the navigation with the map now.")
    else:
        turn = -yaw
        lines.append(f"RESULT: turn the car {abs(turn):.0f} deg {'to the LEFT (counter-clockwise)' if turn > 0 else 'to the RIGHT (clockwise)'}"
                     f" and put it back on the mapping mark, then restart the whole stack and run this check again (it should print ~0 deg).")
    return "\n".join(lines)


def main() -> int:
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--map", required=True, help="prior.pcd of the map")
    ap.add_argument("--seconds", type=float, default=6.0, help="how long to collect the live cloud")
    ap.add_argument("--topic", default="/localization/cloud_registered")
    args = ap.parse_args()

    import rclpy
    from rclpy.node import Node
    from rclpy.qos import qos_profile_sensor_data
    from sensor_msgs.msg import PointCloud2

    prior = load_pcd_xy(Path(args.map).expanduser())
    print(f"map: {len(prior)} points in the wall-height band")
    rclpy.init()
    node = Node("check_start_pose")
    chunks: list[np.ndarray] = []
    state = {"frame": None}

    def on_cloud(msg: PointCloud2) -> None:
        state["frame"] = msg.header.frame_id
        n = msg.width * msg.height
        off = {f.name: f.offset for f in msg.fields}
        raw = np.frombuffer(bytes(msg.data), dtype=np.uint8).reshape(n, msg.point_step)
        P = np.stack([raw[:, off[c]:off[c] + 4].copy().view(np.float32).ravel() for c in "xyz"], 1)
        P = P[np.isfinite(P).all(1) & (P[:, 2] > Z_LO) & (P[:, 2] < Z_HI)]
        chunks.append(P[:, :2].astype(np.float64))

    node.create_subscription(PointCloud2, args.topic, on_cloud, qos_profile_sensor_data)
    t_end = node.get_clock().now().nanoseconds + int(args.seconds * 1e9)
    print(f"collecting {args.seconds:.0f} s of {args.topic} (keep the car still) ...")
    while rclpy.ok() and node.get_clock().now().nanoseconds < t_end:
        rclpy.spin_once(node, timeout_sec=0.1)
    node.destroy_node()
    rclpy.shutdown()
    if not chunks:
        print(f"no messages on {args.topic}: is the LIO running?")
        return 2
    live = np.concatenate(chunks)
    centre = np.zeros(2)  # the cloud is in the LIO frame, the car stands at its origin
    yaw, dx, dy, score, runner = register(prior, live, centre)
    # the car (origin of the LIO frame) lands at `centre + shift` in the map; its heading is the rotation applied
    print(advice(yaw, dx, dy, score, runner))
    return 0


if __name__ == "__main__":
    sys.exit(main())
