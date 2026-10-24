"""Map layer loaders: pgm (P5/P2) + yaml -> meters, PCD ascii/binary/compressed,
bounded work on 1e6 points. Pure Python, no ROS."""

from __future__ import annotations

import random
import shutil
import struct
import time
import zlib
from pathlib import Path

import pytest

import nav_viz_support as support  # noqa: F401 (puts scripts/ on sys.path)
from nav_viz import map_layers as ml

REPO_ROOT = Path(__file__).resolve().parents[2]
RMUL_DIR = REPO_ROOT / "navigation" / "hero2025_nav_bringup" / "maps"


def decode_png(png: bytes) -> tuple[int, int, bytes, bytes]:
    """(width, height, gray plane, alpha plane) of an 8-bit gray+alpha PNG."""
    assert png[:8] == b"\x89PNG\r\n\x1a\n"
    pos, idat, width, height = 8, b"", 0, 0
    while pos < len(png):
        length, tag = struct.unpack(">I4s", png[pos:pos + 8])
        body = png[pos + 8:pos + 8 + length]
        assert zlib.crc32(tag + body) & 0xFFFFFFFF == struct.unpack(">I", png[pos + 8 + length:pos + 12 + length])[0]
        if tag == b"IHDR":
            width, height, depth, ctype = struct.unpack(">IIBB", body[:10])
            assert (depth, ctype) == (8, 4)
        elif tag == b"IDAT":
            idat += body
        pos += 12 + length
    raw = zlib.decompress(idat)
    gray, alpha = bytearray(), bytearray()
    for r in range(height):
        row = raw[r * (1 + 2 * width):(r + 1) * (1 + 2 * width)]
        assert row[0] == 0
        gray += row[1::2]
        alpha += row[2::2]
    return width, height, bytes(gray), bytes(alpha)


def write_map(tmp: Path, pgm: bytes, resolution=0.5, origin="[-1.0, -2.0, 0.0]", extra="") -> Path:
    (tmp / "m.pgm").write_bytes(pgm)
    yaml = tmp / "m.yaml"
    yaml.write_text(f"image: m.pgm\nmode: trinary\nresolution: {resolution}\norigin: {origin}\n"
                    f"negate: 0\noccupied_thresh: 0.65\nfree_thresh: 0.25\n{extra}", encoding="utf-8")
    return yaml


def test_pgm_p5_and_yaml_origin_resolution_to_meters(tmp_path):
    # 4x2: top row  occupied(0) free(254) unknown(128) free ; bottom row all occupied
    pixels = bytes([0, 254, 128, 254, 0, 0, 0, 0])
    yaml = write_map(tmp_path, b"P5\n# comment\n4 2\n255\n" + pixels)
    layer = ml.load_occupancy_map(yaml)
    assert (layer.x_min, layer.y_min, layer.x_max, layer.y_max) == (-1.0, -2.0, 1.0, -1.0)
    w, h, _, alpha = decode_png(layer.png)
    assert (w, h) == (4, 2)
    occ, free, unk = ml.ALPHA_OCCUPIED, ml.ALPHA_FREE, ml.ALPHA_UNKNOWN
    assert list(alpha) == [occ, free, unk, free, occ, occ, occ, occ]  # row 0 is the top (max y)


def test_pgm_p2_ascii_matches_p5(tmp_path):
    values = [0, 254, 128, 254, 0, 0, 0, 0]
    p2 = tmp_path / "a"
    p5 = tmp_path / "b"
    p2.mkdir(); p5.mkdir()
    a = ml.load_occupancy_map(write_map(p2, ("P2\n4 2\n255\n" + " ".join(map(str, values)) + "\n").encode()))
    b = ml.load_occupancy_map(write_map(p5, b"P5\n4 2\n255\n" + bytes(values)))
    assert decode_png(a.png) == decode_png(b.png)


def test_negate_and_maxval(tmp_path):
    # maxval 100, negate=1: value 100 -> p=1 occupied, 0 -> free
    yaml = write_map(tmp_path, b"P5\n2 1\n100\n" + bytes([100, 0]), extra="")
    text = yaml.read_text().replace("negate: 0", "negate: 1")
    yaml.write_text(text)
    _, _, _, alpha = decode_png(ml.load_occupancy_map(yaml).png)
    assert list(alpha) == [ml.ALPHA_OCCUPIED, ml.ALPHA_FREE]


def test_bad_inputs_raise_map_layer_error(tmp_path):
    with pytest.raises(ml.MapLayerError):
        ml.load_occupancy_map(tmp_path / "missing.yaml")
    yaml = write_map(tmp_path, b"P6\n1 1\n255\n\0\0\0")
    with pytest.raises(ml.MapLayerError):
        ml.load_occupancy_map(yaml)
    yaml = write_map(tmp_path, b"P5\n4 4\n255\n\0\0")  # truncated
    with pytest.raises(ml.MapLayerError):
        ml.load_occupancy_map(yaml)
    bad = tmp_path / "bad.yaml"
    bad.write_text("resolution: 0.1\n")
    with pytest.raises(ml.MapLayerError):
        ml.load_occupancy_map(bad)


def test_large_map_is_reduced_and_keeps_thin_walls(tmp_path):
    size = 3000
    rows = bytearray(b"\xfe" * (size * size))  # all free
    rows[1501 * size:1502 * size] = b"\x00" * size  # a 1-pixel occupied wall
    yaml = write_map(tmp_path, f"P5\n{size} {size}\n255\n".encode() + bytes(rows), resolution=0.01, origin="[0, 0, 0]")
    t = time.perf_counter()
    layer = ml.load_occupancy_map(yaml)
    assert time.perf_counter() - t < 20
    assert max(layer.width_px, layer.height_px) <= ml.MAX_IMAGE_PX
    assert layer.x_max == pytest.approx(30.0) and layer.y_max == pytest.approx(30.0)
    _, h, _, alpha = decode_png(layer.png)
    assert ml.ALPHA_OCCUPIED in alpha  # max-pooling keeps the wall


@pytest.mark.skipif(not (RMUL_DIR / "rmul_2027.yaml").exists(), reason="rmul_2027 map not present")
def test_real_rmul_map_extent(tmp_path):
    for name in ("rmul_2027.yaml", "rmul_2027.pgm"):
        shutil.copy(RMUL_DIR / name, tmp_path / name)
    layer = ml.load_occupancy_map(tmp_path / "rmul_2027.yaml")
    assert (layer.x_min, layer.y_min) == (-7.0, -7.125)
    assert layer.x_max == pytest.approx(-7.0 + 544 * 0.025)
    assert layer.y_max == pytest.approx(-7.125 + 385 * 0.025)
    _, _, _, alpha = decode_png(layer.png)
    assert ml.ALPHA_OCCUPIED in alpha and ml.ALPHA_FREE in alpha


# --------------------------------------------------------------------------- PCD

def pcd_header(n, fields="x y z intensity", sizes="4 4 4 4", types="F F F F", data="binary"):
    count = " ".join("1" for _ in fields.split())
    return (f"# .PCD v0.7\nVERSION 0.7\nFIELDS {fields}\nSIZE {sizes}\nTYPE {types}\nCOUNT {count}\n"
            f"WIDTH {n}\nHEIGHT 1\nVIEWPOINT 0 0 0 1 0 0 0\nPOINTS {n}\nDATA {data}\n").encode()


def test_pcd_binary_xyz(tmp_path):
    pts = [(1.0, 2.0, 0.5, 9.0), (3.0, -4.0, 1.0, 8.0), (float("nan"), 0.0, 0.0, 0.0)]
    body = b"".join(struct.pack("<ffff", *p) for p in pts)
    f = tmp_path / "a.pcd"
    f.write_bytes(pcd_header(3) + body)
    xs, ys = ml.read_pcd_xy(f)
    assert xs == [1.0, 3.0] and ys == [2.0, -4.0]  # NaN point dropped


def test_pcd_binary_xyz_only_float64(tmp_path):
    f = tmp_path / "d.pcd"
    f.write_bytes(pcd_header(2, "x y z", "8 8 8", "F F F") + struct.pack("<ddd", 1.5, 2.5, 3.5)
                  + struct.pack("<ddd", -1.5, -2.5, 0.0))
    assert ml.read_pcd_xy(f) == ([1.5, -1.5], [2.5, -2.5])


def test_pcd_ascii(tmp_path):
    f = tmp_path / "b.pcd"
    f.write_bytes(pcd_header(2, data="ascii") + b"1.0 2.0 0.1 5\n-3.5 4.25 0.2 6\n")
    assert ml.read_pcd_xy(f) == ([1.0, -3.5], [2.0, 4.25])


def lzf_literal(data: bytes) -> bytes:
    out = bytearray()
    for i in range(0, len(data), 32):
        chunk = data[i:i + 32]
        out.append(len(chunk) - 1)
        out += chunk
    return bytes(out)


def test_pcd_binary_compressed(tmp_path):
    xs, ys, zs = [1.0, 2.0, 3.0], [4.0, 5.0, 6.0], [0.0, 0.0, 0.0]
    columns = struct.pack("<3f", *xs) + struct.pack("<3f", *ys) + struct.pack("<3f", *zs)
    comp = lzf_literal(columns)
    f = tmp_path / "c.pcd"
    f.write_bytes(pcd_header(3, "x y z", "4 4 4", "F F F", "binary_compressed")
                  + struct.pack("<II", len(comp), len(columns)) + comp)
    assert ml.read_pcd_xy(f) == (xs, ys)


def test_pcd_errors(tmp_path):
    f = tmp_path / "e.pcd"
    f.write_bytes(b"not a pcd")
    with pytest.raises(ml.MapLayerError):
        ml.read_pcd_xy(f)
    with pytest.raises(ml.MapLayerError):
        ml.read_pcd_xy(tmp_path / "missing.pcd")
    f.write_bytes(pcd_header(0))
    with pytest.raises(ml.MapLayerError):
        ml.load_pcd_density(f)  # no points


def test_pcd_density_extent_and_bounded_time_on_a_million_points(tmp_path):
    n = 1_000_000
    rng = random.Random(7)
    vals = []
    for _ in range(n):
        vals.extend((rng.uniform(-10.0, 20.0), rng.uniform(-5.0, 15.0), 0.0, 1.0))
    f = tmp_path / "big.pcd"
    f.write_bytes(pcd_header(n) + struct.pack(f"<{4 * n}f", *vals))
    t = time.perf_counter()
    layer = ml.load_pcd_density(f)
    elapsed = time.perf_counter() - t
    assert elapsed < 30, f"1e6 points took {elapsed:.1f}s"
    assert layer.x_min == pytest.approx(-10.0, abs=0.01) and layer.y_min == pytest.approx(-5.0, abs=0.01)
    assert layer.x_max >= 19.9 and layer.y_max >= 14.9
    assert max(layer.width_px, layer.height_px) <= ml.PCD_TARGET_PX + 2
    _, _, _, alpha = decode_png(layer.png)
    assert max(alpha) > 100


def test_pcd_stride_bounds_points(tmp_path):
    n = 50_000
    f = tmp_path / "s.pcd"
    f.write_bytes(pcd_header(n) + struct.pack(f"<{4 * n}f", *([1.0, 2.0, 3.0, 4.0] * n)))
    xs, ys = ml.read_pcd_xy(f, max_points=1000)
    assert 500 <= len(xs) <= 1000
