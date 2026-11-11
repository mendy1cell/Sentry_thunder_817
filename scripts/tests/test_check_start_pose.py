"""check_start_pose: recovers a known car pose from a synthetic asymmetric room and gives the right instruction."""

import importlib.util
import math
import unittest
from pathlib import Path

import numpy as np

SPEC = importlib.util.spec_from_file_location(
    "check_start_pose", Path(__file__).resolve().parents[1] / "check_start_pose.py")
csp = importlib.util.module_from_spec(SPEC)
SPEC.loader.exec_module(csp)


def room_walls() -> np.ndarray:
    """An asymmetric L-shaped room with a pillar, sampled every 2 cm (2 x 2 samples per cell are enough for the >=2 filter)."""
    poly = [(-4, -3), (7, -3), (7, 1), (3, 1), (3, 6), (-4, 6)]
    pts = []
    for a, b in zip(poly, poly[1:] + poly[:1]):
        n = int(math.dist(a, b) / 0.02)
        t = np.linspace(0.0, 1.0, n)[:, None]
        pts.append(np.array(a) * (1 - t) + np.array(b) * t)
    pillar = np.array([[1.0 + 0.4 * math.cos(s), 2.5 + 0.4 * math.sin(s)] for s in np.linspace(0, 2 * math.pi, 120)])
    return np.concatenate(pts + [pillar])


def live_view(walls: np.ndarray, x: float, y: float, yaw_deg: float) -> np.ndarray:
    a = math.radians(yaw_deg)
    c, s = math.cos(a), math.sin(a)
    d = walls - np.array([x, y])
    # world -> car frame: rotate by -yaw
    return np.stack([c * d[:, 0] + s * d[:, 1], -s * d[:, 0] + c * d[:, 1]], 1)


class CheckStartPoseTests(unittest.TestCase):
    def test_recovers_pose_and_heading(self):
        walls = room_walls()
        for x, y, yaw in ((0.0, 0.0, 0.0), (1.5, 1.0, -37.0), (-1.0, 2.0, 120.0)):
            got_yaw, dx, dy, score, runner = csp.register(walls, live_view(walls, x, y, yaw), np.zeros(2))
            err = abs((got_yaw - yaw + 180.0) % 360.0 - 180.0)
            self.assertLess(err, 2.0, (x, y, yaw, got_yaw))
            self.assertLess(math.hypot(dx - x, dy - y), 0.15, (x, y, yaw, dx, dy))
            self.assertGreater(score, 0.6)
            self.assertLess(runner, 0.9 * score)

    def test_advice_turns_the_car_back(self):
        left = csp.advice(-37.0, 0.05, -0.1, 0.6, 0.3)
        self.assertIn("turn the car 37 deg to the LEFT", left)
        right = csp.advice(25.0, 0.0, 0.0, 0.6, 0.3)
        self.assertIn("turn the car 25 deg to the RIGHT", right)
        self.assertIn("RESULT: OK", csp.advice(2.0, 0.1, -0.1, 0.6, 0.3))

    def test_ambiguous_match_is_not_trusted(self):
        self.assertIn("not reliable", csp.advice(10.0, 0.0, 0.0, 0.5, 0.49))
        self.assertIn("not reliable", csp.advice(10.0, 0.0, 0.0, 0.2, 0.1))


if __name__ == "__main__":
    unittest.main()
