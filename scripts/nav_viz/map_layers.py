"""Background layers for the trajectory plot: occupancy map and PCD density.

Pure Python (stdlib only). Both loaders return a :class:`MapLayer` holding a
small grayscale+alpha PNG and its extent in meters (map frame), so the
renderer can embed it as a data URI. Work is bounded: occupancy maps are
block-reduced to at most ``MAX_IMAGE_PX`` on the long side with C-speed bytes
operations, PCD files are strided to at most ``MAX_PCD_POINTS`` points.
"""

from __future__ import annotations

import math
import struct
import zlib
from dataclasses import dataclass
from pathlib import Path
from typing import Final

MAX_IMAGE_PX: Final = 1400
MAX_PCD_POINTS: Final = 2_000_000
PCD_TARGET_PX: Final = 1000
INK_GRAY: Final = 137  # mid gray (0x89): readable on both light and dark surfaces

ALPHA_UNKNOWN: Final = 0
ALPHA_FREE: Final = 34
ALPHA_OCCUPIED: Final = 170


class MapLayerError(Exception):
    """A layer file is unreadable or unsupported (callers treat it as 'no layer')."""


@dataclass(frozen=True)
class MapLayer:
    kind: str  # "occupancy" | "pcd"
    description: str
    png: bytes
    x_min: float
    y_min: float
    x_max: float
    y_max: float
    width_px: int
    height_px: int


# ---------------------------------------------------------------------------
# PNG
# ---------------------------------------------------------------------------

def encode_png_gray_alpha(width: int, height: int, gray: bytes, alpha: bytes) -> bytes:
    """8-bit grayscale+alpha PNG from row-major ``gray`` and ``alpha`` planes."""
    if len(gray) != width * height or len(alpha) != width * height:
        raise ValueError("plane size does not match width*height")
    rows = bytearray()
    interleaved = bytearray(2 * width)
    for r in range(height):
        interleaved[0::2] = gray[r * width:(r + 1) * width]
        interleaved[1::2] = alpha[r * width:(r + 1) * width]
        rows.append(0)
        rows += interleaved

    def chunk(tag: bytes, data: bytes) -> bytes:
        body = tag + data
        return struct.pack(">I", len(data)) + body + struct.pack(">I", zlib.crc32(body) & 0xFFFFFFFF)

    header = struct.pack(">IIBBBBB", width, height, 8, 4, 0, 0, 0)
    return (
        b"\x89PNG\r\n\x1a\n" + chunk(b"IHDR", header)
        + chunk(b"IDAT", zlib.compress(bytes(rows), 6)) + chunk(b"IEND", b"")
    )


# ---------------------------------------------------------------------------
# occupancy map (pgm + yaml)
# ---------------------------------------------------------------------------

def parse_map_yaml(text: str) -> dict[str, object]:
    """Tiny ``key: value`` parser for nav2 map yaml (no PyYAML dependency)."""
    out: dict[str, object] = {}
    for raw in text.splitlines():
        line = raw.split("#", 1)[0].strip()
        if not line or ":" not in line:
            continue
        key, _, value = line.partition(":")
        key, value = key.strip(), value.strip()
        if value.startswith("["):
            try:
                out[key] = [float(v) for v in value.strip("[]").split(",") if v.strip()]
            except ValueError as error:
                raise MapLayerError(f"bad list for {key!r}: {value}") from error
        else:
            value = value.strip("'\"")
            try:
                out[key] = float(value)
            except ValueError:
                out[key] = value
    return out


def read_pgm(path: Path) -> tuple[int, int, bytes]:
    """(width, height, pixels scaled to 0..255). Supports P5 and P2."""
    data = path.read_bytes()
    pos = 0
    tokens: list[bytes] = []

    def next_token() -> bytes:
        nonlocal pos
        while pos < len(data):
            if data[pos:pos + 1] == b"#":
                while pos < len(data) and data[pos:pos + 1] not in (b"\n", b"\r"):
                    pos += 1
            elif data[pos:pos + 1].isspace():
                pos += 1
            else:
                break
        start = pos
        while pos < len(data) and not data[pos:pos + 1].isspace():
            pos += 1
        if start == pos:
            raise MapLayerError(f"{path}: truncated pgm header")
        return data[start:pos]

    magic = next_token()
    if magic not in (b"P5", b"P2"):
        raise MapLayerError(f"{path}: not a P5/P2 pgm (magic {magic!r})")
    try:
        width, height, maxval = (int(next_token()) for _ in range(3))
    except ValueError as error:
        raise MapLayerError(f"{path}: bad pgm header") from error
    if width <= 0 or height <= 0 or not 0 < maxval < 256:
        raise MapLayerError(f"{path}: unsupported pgm size/maxval {width}x{height}/{maxval}")
    if magic == b"P5":
        pos += 1  # single whitespace byte after maxval
        pixels = data[pos:pos + width * height]
    else:
        values = data[pos:].split()
        try:
            pixels = bytes(int(v) for v in values[:width * height])
        except ValueError as error:
            raise MapLayerError(f"{path}: bad ascii pgm value") from error
    if len(pixels) != width * height:
        raise MapLayerError(f"{path}: pgm has {len(pixels)} pixels, expected {width * height}")
    if maxval != 255:
        pixels = bytes(min(255, v * 255 // maxval) for v in pixels)
    return width, height, pixels


def load_occupancy_map(yaml_path: str | Path) -> MapLayer:
    yaml_path = Path(yaml_path)
    try:
        meta = parse_map_yaml(yaml_path.read_text(encoding="utf-8"))
        image = meta.get("image")
        resolution = float(meta.get("resolution", 0.0))  # type: ignore[arg-type]
        origin = meta.get("origin")
        if not isinstance(image, str) or resolution <= 0 or not isinstance(origin, list) or len(origin) < 2:
            raise MapLayerError(f"{yaml_path}: needs image, resolution > 0 and origin")
        width, height, pixels = read_pgm((yaml_path.parent / image))
    except OSError as error:
        raise MapLayerError(f"cannot read map {yaml_path}: {error}") from error
    negate = int(float(meta.get("negate", 0)))  # type: ignore[arg-type]
    occ_t = float(meta.get("occupied_thresh", 0.65))  # type: ignore[arg-type]
    free_t = float(meta.get("free_thresh", 0.25))  # type: ignore[arg-type]

    # class code per gray value: 0 unknown, 1 free, 2 occupied (bit flags, OR-able)
    table = bytearray(256)
    for v in range(256):
        p = v / 255.0 if negate else (255 - v) / 255.0
        table[v] = 2 if p > occ_t else (1 if p < free_t else 0)
    classes = pixels.translate(bytes(table))

    factor = max(1, math.ceil(max(width, height) / MAX_IMAGE_PX))
    out_w, out_h = -(-width // factor), -(-height // factor)
    alpha_table = bytes([ALPHA_UNKNOWN, ALPHA_FREE, ALPHA_OCCUPIED, ALPHA_OCCUPIED] + [0] * 252)
    alpha = bytearray()
    for oy in range(out_h):
        acc = 0
        for r in range(oy * factor, min(height, (oy + 1) * factor)):
            acc |= int.from_bytes(classes[r * width:(r + 1) * width].ljust(out_w * factor, b"\0"), "little")
        row = acc.to_bytes(out_w * factor, "little")
        if factor > 1:
            merged = 0
            for k in range(factor):
                merged |= int.from_bytes(row[k::factor], "little")
            row = merged.to_bytes(out_w, "little")
        alpha += row[:out_w].translate(alpha_table)
    gray = bytes([INK_GRAY]) * (out_w * out_h)
    x_min, y_min = float(origin[0]), float(origin[1])
    notes = f"occupancy map {yaml_path.name}: {width}x{height} px @ {resolution:g} m/px"
    if len(origin) > 2 and abs(float(origin[2])) > 1e-6:
        notes += " (origin yaw ignored)"
    return MapLayer(
        "occupancy", notes, encode_png_gray_alpha(out_w, out_h, gray, bytes(alpha)),
        x_min, y_min, x_min + width * resolution, y_min + height * resolution, out_w, out_h,
    )


# ---------------------------------------------------------------------------
# PCD
# ---------------------------------------------------------------------------

def _lzf_decompress(data: bytes, out_len: int) -> bytes:
    out = bytearray()
    i, n = 0, len(data)
    while i < n:
        ctrl = data[i]
        i += 1
        if ctrl < 32:
            out += data[i:i + ctrl + 1]
            i += ctrl + 1
        else:
            length = ctrl >> 5
            if length == 7:
                length += data[i]
                i += 1
            ref = len(out) - ((ctrl & 0x1F) << 8) - data[i] - 1
            i += 1
            if ref < 0:
                raise MapLayerError("corrupt LZF stream in PCD")
            for _ in range(length + 2):
                out.append(out[ref])
                ref += 1
    if len(out) != out_len:
        raise MapLayerError("LZF size mismatch in PCD")
    return bytes(out)


_PCD_TYPES: Final = {("F", 4): "f", ("F", 8): "d", ("U", 1): "B", ("U", 2): "H", ("U", 4): "I",
                     ("U", 8): "Q", ("I", 1): "b", ("I", 2): "h", ("I", 4): "i", ("I", 8): "q"}


def read_pcd_xy(path: str | Path, max_points: int = MAX_PCD_POINTS) -> tuple[list[float], list[float]]:
    """x and y of a PCD (ascii, binary or binary_compressed), strided to ``max_points``."""
    path = Path(path)
    try:
        raw = path.read_bytes()
    except OSError as error:
        raise MapLayerError(f"cannot read pcd {path}: {error}") from error
    end = raw.find(b"DATA")
    nl = raw.find(b"\n", end) if end >= 0 else -1
    if end < 0 or nl < 0:
        raise MapLayerError(f"{path}: no DATA line in PCD header")
    header = {}
    for line in raw[:nl].decode("ascii", "replace").splitlines():
        parts = line.split()
        if parts and not parts[0].startswith("#"):
            header[parts[0].upper()] = parts[1:]
    fields = header.get("FIELDS", [])
    if "x" not in fields or "y" not in fields:
        raise MapLayerError(f"{path}: PCD has no x/y fields")
    sizes = [int(s) for s in header.get("SIZE", [])]
    types = header.get("TYPE", [])
    counts = [int(c) for c in header.get("COUNT", ["1"] * len(fields))]
    points = int(header.get("POINTS", ["0"])[0])
    mode = header.get("DATA", [""])[0].lower()
    body = raw[nl + 1:]
    xi, yi = fields.index("x"), fields.index("y")
    if points <= 0:
        return [], []
    stride = max(1, math.ceil(points / max_points))

    if mode == "ascii":
        col_x = sum(counts[:xi])
        col_y = sum(counts[:yi])
        xs: list[float] = []
        ys: list[float] = []
        lines = body.splitlines()
        for line in lines[:points:stride]:
            cols = line.split()
            try:
                x, y = float(cols[col_x]), float(cols[col_y])
            except (ValueError, IndexError):
                continue
            if math.isfinite(x) and math.isfinite(y):
                xs.append(x)
                ys.append(y)
        return xs, ys

    if mode not in ("binary", "binary_compressed"):
        raise MapLayerError(f"{path}: unsupported PCD DATA mode {mode!r}")
    try:
        codes = [_PCD_TYPES[(t, s)] for t, s in zip(types, sizes)]
    except KeyError as error:
        raise MapLayerError(f"{path}: unsupported PCD field type {error}") from error

    if mode == "binary_compressed":
        comp, uncomp = struct.unpack_from("<II", body, 0)
        body = _lzf_decompress(body[8:8 + comp], uncomp)
        # column-wise layout: all x, then all y, ...
        offsets = []
        pos = 0
        for code, cnt in zip(codes, counts):
            offsets.append(pos)
            pos += struct.calcsize("<" + code) * cnt * points
        def column(i: int) -> list[float]:
            fmt = "<" + codes[i] * (points * counts[i])
            vals = struct.unpack_from(fmt, body, offsets[i])
            return list(vals[0::counts[i]][::stride])
        xs, ys = column(xi), column(yi)
    else:
        fmt = "<" + "".join(f"{c}{code}" if c > 1 else code for code, c in zip(codes, counts))
        rec = struct.calcsize(fmt)
        if len(body) < rec * points:
            points = len(body) // rec
        offsets_in_rec = []
        pos = 0
        for code, cnt in zip(codes, counts):
            offsets_in_rec.append(pos)
            pos += struct.calcsize("<" + code) * cnt
        fx = "<" + "x" * offsets_in_rec[xi] + codes[xi]
        fy = "<" + "x" * offsets_in_rec[yi] + codes[yi]
        xs, ys = [], []
        view = memoryview(body)[: rec * points]
        sx = struct.Struct(fx)
        sy = struct.Struct(fy)
        for off in range(0, rec * points, rec * stride):
            xs.append(sx.unpack_from(view, off)[0])
            ys.append(sy.unpack_from(view, off)[0])
    pairs = [(x, y) for x, y in zip(xs, ys) if math.isfinite(x) and math.isfinite(y)]
    return [p[0] for p in pairs], [p[1] for p in pairs]


def load_pcd_density(path: str | Path) -> MapLayer:
    """Top-down point density of a PCD as a faint gray wash."""
    path = Path(path)
    xs, ys = read_pcd_xy(path)
    if not xs:
        raise MapLayerError(f"{path}: PCD contains no usable points")
    x_min, x_max, y_min, y_max = min(xs), max(xs), min(ys), max(ys)
    span = max(x_max - x_min, y_max - y_min, 1e-6)
    res = max(0.05, span / PCD_TARGET_PX)
    width = int((x_max - x_min) / res) + 1
    height = int((y_max - y_min) / res) + 1
    counts = [0] * (width * height)
    inv = 1.0 / res
    for x, y in zip(xs, ys):
        # image row 0 is the top (max y)
        counts[(height - 1 - int((y - y_min) * inv)) * width + int((x - x_min) * inv)] += 1
    ranked = sorted(c for c in counts if c)
    ref = math.log1p(ranked[int(0.99 * (len(ranked) - 1))]) or 1.0
    alpha = bytearray(len(counts))
    for i, c in enumerate(counts):
        if c:
            alpha[i] = min(ALPHA_OCCUPIED, 30 + int(180 * min(1.0, math.log1p(c) / ref)))
    return MapLayer(
        "pcd", f"prior PCD {path.name}: {len(xs)} pts, {res:.3f} m cells",
        encode_png_gray_alpha(width, height, bytes([INK_GRAY]) * len(counts), bytes(alpha)),
        x_min, y_min, x_min + width * res, y_min + height * res, width, height,
    )
