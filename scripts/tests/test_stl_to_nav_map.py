"""Behaviour tests for scripts/stl_to_nav_map.py (STL arena -> Nav2 static map).

Synthetic meshes pin each rule (ramp passes, step does not, low tunnel is
occupied, high bridge is not, unreachable tops are occupied); the RMUL 2027
mesh pins the real arena features found in sim (the two 0.25 m tunnels the
robot drove through and the 0.2 m step blocks).
"""
from __future__ import annotations

import math
import sys
import tempfile
import unittest
from pathlib import Path

import numpy as np

SCRIPTS_DIR = Path(__file__).resolve().parents[1]
REPO_ROOT = SCRIPTS_DIR.parent
sys.path.insert(0, str(SCRIPTS_DIR))

import stl_to_nav_map as m  # noqa: E402

RMUL_SDF = REPO_ROOT / 'common/gz_livox_simulation/worlds/rmul_2027.sdf'
RMUL_SPAWN = (6.5, 6.6, 0.0)   # gz_simulation.launch.py RMUL_2027_CONFIG


def _oriented(faces: list[list[np.ndarray]], centre: np.ndarray) -> list[np.ndarray]:
    """Triangulate convex faces with normals pointing away from `centre`."""
    out = []
    for face in faces:
        for k in range(1, len(face) - 1):  # fan triangulation of a convex polygon
            tri = [face[0], face[k], face[k + 1]]
            tri = np.array(tri, dtype=float)
            normal = np.cross(tri[1] - tri[0], tri[2] - tri[0])
            if np.dot(normal, tri.mean(axis=0) - centre) < 0:
                tri = tri[[0, 2, 1]]
            out.append(tri)
    return out


def box(x0, x1, y0, y1, z0, z1) -> list[np.ndarray]:
    p = {(i, j, k): np.array([(x0, x1)[i], (y0, y1)[j], (z0, z1)[k]])
         for i in (0, 1) for j in (0, 1) for k in (0, 1)}
    faces = [[p[0, 0, k], p[1, 0, k], p[1, 1, k], p[0, 1, k]] for k in (0, 1)]
    faces += [[p[i, 0, 0], p[i, 1, 0], p[i, 1, 1], p[i, 0, 1]] for i in (0, 1)]
    faces += [[p[0, j, 0], p[1, j, 0], p[1, j, 1], p[0, j, 1]] for j in (0, 1)]
    return _oriented(faces, np.array([(x0 + x1) / 2, (y0 + y1) / 2, (z0 + z1) / 2]))


def wedge(x0, x1, y0, y1, height) -> list[np.ndarray]:
    """Ramp rising from z 0 at x0 to `height` at x1."""
    a, b = np.array([x0, y0, 0.0]), np.array([x1, y0, 0.0])
    c, d = np.array([x1, y0, height]), np.array([x0, y1, 0.0])
    e, f = np.array([x1, y1, 0.0]), np.array([x1, y1, height])
    faces = [[a, b, e, d], [b, e, f, c], [a, c, f, d], [a, b, c], [d, e, f]]
    return _oriented(faces, np.array([(2 * x1 + x0) / 3, (y0 + y1) / 2, height / 3]))


def synthetic_arena() -> np.ndarray:
    """Map-frame test arena; the spawn point is (0, 0) on the floor."""
    tris = []
    tris += box(-1, 6, -2, 2, -0.1, 0.0)             # floor slab, top z 0
    tris += box(1, 2, 1, 2, 0.0, 0.2)                # 0.2 m step block
    tris += wedge(2.5, 4.5, -2, -1, 0.3)             # 8.5 deg ramp ...
    tris += box(4.5, 6, -2, -1, 0.0, 0.3)            # ... up to a 0.3 m platform
    tris += box(3, 4, 0, 1, 0.25, 0.35)              # 0.25 m tunnel ceiling
    tris += box(-0.8, -0.4, -1.5, -1.0, 0.8, 0.9)    # 0.8 m bridge (robot fits under)
    return np.array(tris)


class SyntheticArenaTest(unittest.TestCase):
    @classmethod
    def setUpClass(cls) -> None:
        cls.result = m.build_map(synthetic_arena(), m.MapParams())

    def category(self, x: float, y: float) -> int:
        row, col = self.result.cell_of(x, y)
        return int(self.result.category[row, col])

    def test_spawn_and_floor_are_free(self) -> None:
        self.assertEqual(self.category(0.0, 0.0), m.FREE_FLAT)
        self.assertEqual(self.category(5.5, 1.5), m.FREE_FLAT)

    def test_step_top_is_unreachable(self) -> None:
        self.assertEqual(self.category(1.5, 1.5), m.UNREACHABLE)

    def test_ramp_and_platform_are_reachable(self) -> None:
        self.assertEqual(self.category(3.5, -1.5), m.FREE_SLOPE)
        self.assertEqual(self.category(5.2, -1.5), m.FREE_FLAT)

    def test_ramp_side_drop_is_occupied(self) -> None:
        # Next to the raised ramp the floor is 0.2 m lower: not drivable across.
        row, col = self.result.cell_of(4.2, -1.0)
        self.assertTrue(self.result.occupied[row - 1:row + 2, col].any())

    def test_low_tunnel_is_occupied(self) -> None:
        self.assertEqual(self.category(3.5, 0.5), m.LOW_CLEARANCE)

    def test_floor_under_high_bridge_stays_free(self) -> None:
        self.assertEqual(self.category(-0.6, -1.25), m.FREE_FLAT)

    def test_outside_the_mesh_is_occupied(self) -> None:
        self.assertEqual(self.category(-1.3, 0.0), m.OUTSIDE)

    def test_slope_limit_blocks_a_steeper_ramp(self) -> None:
        strict = m.build_map(synthetic_arena(), m.MapParams(max_slope_deg=5.0))
        row, col = strict.cell_of(5.2, -1.5)
        self.assertEqual(int(strict.category[row, col]), m.UNREACHABLE)

    def test_robot_height_decides_the_bridge(self) -> None:
        tall = m.build_map(synthetic_arena(), m.MapParams(robot_height=0.9))
        row, col = tall.cell_of(-0.6, -1.25)
        self.assertEqual(int(tall.category[row, col]), m.LOW_CLEARANCE)

    def test_spawn_without_a_surface_is_rejected(self) -> None:
        moved = synthetic_arena().copy()
        moved[..., 0] += 10.0
        with self.assertRaises(ValueError):
            m.build_map(moved, m.MapParams())


class OutputFormatTest(unittest.TestCase):
    def test_pgm_yaml_follow_map_server_convention(self) -> None:
        result = m.build_map(synthetic_arena(), m.MapParams())
        with tempfile.TemporaryDirectory() as tmp:
            pgm, yaml_path = m.write_map(result, Path(tmp) / 'arena', {'spawn': [0, 0, 0]})
            data = pgm.read_bytes()
            header = data.split(b'\n', 3)
            self.assertEqual(header[0], b'P5')
            self.assertEqual(header[1], b'%d %d' % (result.cols, result.rows))
            pixels = np.frombuffer(header[3], dtype=np.uint8).reshape(result.rows, result.cols)
            self.assertTrue(set(np.unique(pixels)) <= {m.PGM_OCCUPIED, m.PGM_FREE})
            # PGM row 0 is the top (max y): the spawn cell counted from the bottom.
            row, col = result.cell_of(0.0, 0.0)
            self.assertEqual(pixels[result.rows - 1 - row, col], m.PGM_FREE)
            row, col = result.cell_of(1.5, 1.5)
            self.assertEqual(pixels[result.rows - 1 - row, col], m.PGM_OCCUPIED)
            text = yaml_path.read_text(encoding='utf-8')
            self.assertIn(f'image: {pgm.name}', text)
            self.assertIn('mode: trinary', text)
            self.assertIn(f'origin: [{result.origin[0]:.4f}, {result.origin[1]:.4f}, 0.0]', text)
            self.assertEqual(m.read_generator(yaml_path), {'spawn': [0, 0, 0]})

    def test_world_to_map_applies_spawn_yaw(self) -> None:
        spawn = (2.0, 1.0, math.pi / 2)
        world = np.array([[[2.0, 3.0, 0.5]] * 3])     # 2 m along the spawn heading
        mapped = m.world_to_map(world, spawn)
        np.testing.assert_allclose(mapped[0, 0], [2.0, 0.0, 0.5], atol=1e-12)


class RmulArenaTest(unittest.TestCase):
    """The real RMUL 2027 mesh, placed exactly as rmul_2027.sdf places it."""

    @classmethod
    def setUpClass(cls) -> None:
        stl, scale, pose = m.parse_world_sdf(RMUL_SDF)
        cls.scale, cls.pose = scale, pose
        triangles = m.world_to_map(m.place_mesh(m.load_stl(stl), scale, pose), RMUL_SPAWN)
        cls.result = m.build_map(triangles, m.MapParams())

    def category(self, x: float, y: float) -> int:
        row, col = self.result.cell_of(x, y)
        return int(self.result.category[row, col])

    def test_world_pose_is_read_from_the_sdf(self) -> None:
        np.testing.assert_allclose(self.scale, [0.001] * 3)
        np.testing.assert_allclose(self.pose, [0, 0, 0.52, -math.pi / 2, 0, 0], atol=1e-6)

    def test_spawn_and_open_floor_are_free(self) -> None:
        self.assertEqual(self.result.stats['seed_height'], 0.1)
        self.assertEqual(self.category(0.0, 0.0), m.FREE_FLAT)
        self.assertEqual(self.category(3.0, 0.0), m.FREE_FLAT)

    def test_both_tunnels_are_occupied(self) -> None:
        for x, y in ((-2.7, 1.2), (2.3, -5.8)):
            with self.subTest(x=x, y=y):
                self.assertEqual(self.category(x, y), m.LOW_CLEARANCE)
                row, col = self.result.cell_of(x, y)
                self.assertAlmostEqual(self.result.overhead_clearance[row, col], 0.25, delta=0.03)

    def test_step_blocks_are_occupied(self) -> None:
        for x, y in ((-2.7, -1.3), (2.3, -3.3)):
            with self.subTest(x=x, y=y):
                self.assertEqual(self.category(x, y), m.UNREACHABLE)


class CommittedMapsUpToDateTest(unittest.TestCase):
    """maps/<world>.pgm/.yaml are generated files: regenerate after a world, spawn or rule change."""

    MAPS_DIR = REPO_ROOT / 'navigation/hero2025_nav_bringup/maps'
    GZ_LAUNCH = REPO_ROOT / 'common/gz_livox_simulation/launch/gz_simulation.launch.py'

    def spawn_of(self, config: str) -> tuple[float, float, float]:
        import ast
        tree = ast.parse(self.GZ_LAUNCH.read_text(encoding='utf-8'))
        for node in ast.walk(tree):
            targets = (node.targets if isinstance(node, ast.Assign)
                       else [node.target] if isinstance(node, ast.AnnAssign) else [])
            if (isinstance(getattr(node, 'value', None), ast.Call)
                    and any(getattr(t, 'id', '') == config for t in targets)):
                _, x, y, _, yaw = [ast.literal_eval(a) for a in node.value.args]
                return float(x), float(y), float(yaw)
        self.fail(f'{config} not found in {self.GZ_LAUNCH.name}')

    def test_rmul_2027_map_matches_world_and_spawn(self) -> None:
        yaml_path = self.MAPS_DIR / 'rmul_2027.yaml'
        recorded = m.read_generator(yaml_path)
        stl, scale, pose = m.parse_world_sdf(RMUL_SDF)
        spawn = self.spawn_of('RMUL_2027_CONFIG')
        self.assertEqual(recorded['spawn'], list(spawn), 'spawn changed: regenerate the map')
        params = m.MapParams(resolution=recorded['resolution'], robot_height=recorded['robot_height'],
                             max_slope_deg=recorded['max_slope_deg'], max_step=recorded['max_step'])
        triangles = m.world_to_map(m.place_mesh(m.load_stl(stl), scale, pose), spawn)
        result = m.build_map(triangles, params)
        with tempfile.TemporaryDirectory() as tmp:
            pgm, yml = m.write_map(result, Path(tmp) / 'rmul_2027', recorded)
            self.assertEqual(pgm.read_bytes(), (self.MAPS_DIR / 'rmul_2027.pgm').read_bytes(),
                             'rmul_2027.pgm is stale: rerun scripts/stl_to_nav_map.py')
            self.assertEqual(
                [l for l in yml.read_text().splitlines() if not l.startswith('image:')],
                [l for l in yaml_path.read_text().splitlines() if not l.startswith('image:')])


if __name__ == '__main__':
    unittest.main()
