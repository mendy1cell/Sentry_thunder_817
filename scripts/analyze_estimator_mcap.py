#!/usr/bin/env python3
"""Offline analyzer for AutoAim EstimatorRecorder MCAP files.

Reads vision/autoaim/logs/estimator/session_*/estimator_*.mcap without requiring
ROS or the Python `mcap` package (uses system libzstd.so.1 via ctypes and
supports unclosed/truncated MCAP files when autoaim was stopped with Ctrl-C).

Usage:
  python3 scripts/analyze_estimator_mcap.py
  python3 scripts/analyze_estimator_mcap.py path/to/estimator_0.mcap
  python3 scripts/analyze_estimator_mcap.py path/to/session_dir --plot out.png
"""

from __future__ import annotations

import argparse
import ctypes
import glob
import os
import struct
import sys
from pathlib import Path
from typing import List, Tuple

import numpy as np

MAGIC = b"\x89MCAP0\r\n"
RECORD_FMT = "<HQf4f12ffffBBBB"
RECORD_SIZE = struct.calcsize(RECORD_FMT)  # 94 bytes
STATE_NAMES = {0: "LOST", 1: "DETECTING", 2: "TRACKING", 3: "TEMP_LOST"}
DEFAULT_LOG_ROOT = Path(__file__).resolve().parent.parent / "vision" / "autoaim" / "logs" / "estimator"


def _load_zstd():
    lib = ctypes.CDLL("libzstd.so.1")
    lib.ZSTD_decompress.argtypes = [ctypes.c_void_p, ctypes.c_size_t, ctypes.c_void_p, ctypes.c_size_t]
    lib.ZSTD_decompress.restype = ctypes.c_size_t
    lib.ZSTD_isError.argtypes = [ctypes.c_size_t]
    lib.ZSTD_isError.restype = ctypes.c_uint
    return lib


def parse_mcap_messages(path: Path, libzstd) -> Tuple[List[bytes], dict]:
    data = path.read_bytes()
    if data[:8] != MAGIC:
        raise ValueError(f"{path}: invalid MCAP magic")
    has_footer = data[-8:] == MAGIC
    pos = 8
    end = len(data) - (8 if has_footer else 0)
    msgs: List[bytes] = []
    chunks = 0
    truncated = False

    def parse_records(buf: bytes) -> None:
        p = 0
        n = len(buf)
        while p + 9 <= n:
            op = buf[p]
            rlen = struct.unpack_from("<Q", buf, p + 1)[0]
            p += 9
            if p + rlen > n:
                break
            payload = buf[p : p + rlen]
            p += rlen
            if op == 0x05:  # Message
                msgs.append(payload[22:])

    while pos + 9 <= end:
        op = data[pos]
        rlen = struct.unpack_from("<Q", data, pos + 1)[0]
        pos += 9
        if pos + rlen > end:
            truncated = True
            break
        payload = data[pos : pos + rlen]
        pos += rlen
        if op == 0x06:  # Chunk
            chunks += 1
            _, _, uncomp_sz, _, comp_len = struct.unpack_from("<QQQII", payload, 0)
            comp_name = payload[32 : 32 + comp_len].decode("ascii")
            rec_len = struct.unpack_from("<Q", payload, 32 + comp_len)[0]
            comp_data = payload[40 + comp_len : 40 + comp_len + rec_len]
            if comp_name == "zstd":
                out = ctypes.create_string_buffer(uncomp_sz)
                res = libzstd.ZSTD_decompress(out, uncomp_sz, comp_data, len(comp_data))
                if libzstd.ZSTD_isError(res):
                    raise RuntimeError(f"{path}: zstd decompress error {res}")
                parse_records(out.raw[:res])
            elif comp_name == "":
                parse_records(comp_data)
            else:
                raise RuntimeError(f"{path}: unsupported chunk compression '{comp_name}'")
        elif op == 0x05:
            msgs.append(payload[22:])
        elif op == 0x02:  # Footer
            break

    meta = {
        "size_kb": len(data) / 1024.0,
        "has_footer": has_footer,
        "chunks": chunks,
        "truncated": truncated,
        "messages": len(msgs),
    }
    return msgs, meta


def resolve_inputs(target: str | None) -> List[Path]:
    if target is None:
        sessions = sorted(DEFAULT_LOG_ROOT.glob("session_*"), key=lambda p: p.stat().st_mtime)
        if not sessions:
            raise FileNotFoundError(f"No session_* found under {DEFAULT_LOG_ROOT}")
        p = sessions[-1]
    else:
        p = Path(target)
    if p.is_dir():
        files = sorted(p.glob("estimator_*.mcap"))
        if not files:
            raise FileNotFoundError(f"No estimator_*.mcap found in {p}")
        return files
    if not p.exists():
        raise FileNotFoundError(f"File not found: {p}")
    return [p]


def analyze(files: List[Path], plot_path: str | None) -> None:
    libzstd = _load_zstd()
    all_msgs: List[bytes] = []
    for f in files:
        msgs, meta = parse_mcap_messages(f, libzstd)
        print(
            f"[MCAP] {f} | {meta['size_kb']:.1f} KB | chunks={meta['chunks']} | "
            f"footer={meta['has_footer']} | truncated={meta['truncated']} | msgs={meta['messages']}"
        )
        all_msgs.extend(msgs)

    rows = [struct.unpack(RECORD_FMT, m) for m in all_msgs if len(m) == RECORD_SIZE]
    if not rows:
        print("没有解析到有效 EstimatorRecord。")
        return

    n = len(rows)
    ts = np.array([r[1] for r in rows], dtype=np.int64)
    t = (ts - ts[0]) * 1e-9
    dt = np.array([r[2] for r in rows], dtype=np.float64)
    meas = np.array([r[3:7] for r in rows], dtype=np.float64)      # x, y, z, yaw
    state = np.array([r[7:19] for r in rows], dtype=np.float64)    # xc,vxc,yc,vyc,za,vza,yaw,vyaw,r1,r2,dz1,dz2
    nis = np.array([r[19] for r in rows], dtype=np.float64)
    dist = np.array([r[20] for r in rows], dtype=np.float64)
    tracking = np.array([r[22] for r in rows], dtype=np.int32)
    tstate = np.array([r[23] for r in rows], dtype=np.int32)
    mvalid = np.array([r[25] for r in rows], dtype=np.int32)

    dt_pos = dt[1:] if n > 1 else dt
    print("\n=== 1. 基本概览 ===")
    print(f"总帧数: {n}, 时长: {t[-1]:.2f} s, 平均帧率: {n / max(t[-1], 1e-6):.1f} Hz")
    print(
        f"dt (ms): median={np.median(dt_pos)*1e3:.2f}, p95={np.percentile(dt_pos,95)*1e3:.2f}, "
        f"p99={np.percentile(dt_pos,99)*1e3:.2f}, max={np.max(dt_pos)*1e3:.2f} "
        f"(>30ms: {int(np.sum(dt_pos > 0.03))})"
    )

    print("\n=== 2. 状态机与掉跟统计 ===")
    for k, name in STATE_NAMES.items():
        cnt = int(np.sum(tstate == k))
        print(f"  {name:10s}: {cnt:6d} 帧 ({100.0 * cnt / n:5.1f}%)")
    drops_total = int(np.sum((tstate[:-1] == 2) & (tstate[1:] == 3)))
    drops_no_det = int(np.sum((tstate[:-1] == 2) & (tstate[1:] == 3) & (mvalid[1:] == 0)))
    drops_mismatch = drops_total - drops_no_det
    print(f"  TRACKING->TEMP_LOST: {drops_total} 次 (漏检={drops_no_det}, 有观测未匹配={drops_mismatch})")

    # Check TEMP_LOST tracking flicker (0 -> 1 transitions while continuously in TEMP_LOST)
    tl_flicker = int(
        np.sum((tstate[:-1] == 3) & (tstate[1:] == 3) & (tracking[:-1] == 0) & (tracking[1:] == 1))
    )
    print(f"  TEMP_LOST 期间 tracking 0->1 抖动次数: {tl_flicker}")

    mask = (tstate == 2) & (mvalid == 1)
    n_trk = int(np.sum(mask))
    if n_trk == 0:
        print("\n无 TRACKING 且有观测的帧，跳过滤波分析。")
        return

    st_m, me_m, nis_m, dist_m = state[mask], meas[mask], nis[mask], dist[mask]
    pred_x = st_m[:, 0] - st_m[:, 8] * np.cos(st_m[:, 6])
    pred_y = st_m[:, 2] - st_m[:, 8] * np.sin(st_m[:, 6])
    ex = me_m[:, 0] - pred_x
    ey = me_m[:, 1] - pred_y
    ez = me_m[:, 2] - st_m[:, 4]
    eyaw = np.arctan2(np.sin(me_m[:, 3] - st_m[:, 6]), np.cos(me_m[:, 3] - st_m[:, 6]))
    norm_xy = np.maximum(np.hypot(me_m[:, 0], me_m[:, 1]), 1e-6)
    e_rad = (ex * me_m[:, 0] + ey * me_m[:, 1]) / norm_xy
    e_lat = (-ex * me_m[:, 1] + ey * me_m[:, 0]) / norm_xy

    print(f"\n=== 3. TRACKING 滤波质量 (N={n_trk}, 距离 med={np.median(dist_m):.2f}m [{np.min(dist_m):.2f}~{np.max(dist_m):.2f}m]) ===")
    print(
        f"  NIS (理想均值≈4.0, 95%分位=9.49): mean={np.mean(nis_m):.2f}, med={np.median(nis_m):.2f}, "
        f"p90={np.percentile(nis_m,90):.2f}, p95={np.percentile(nis_m,95):.2f}, "
        f"<2.0: {100*np.mean(nis_m<2.0):.1f}%, >9.49: {100*np.mean(nis_m>9.49):.1f}%"
    )
    print(f"  径向(深度)残差 (mm): med={np.median(np.abs(e_rad))*1e3:5.1f}, p95={np.percentile(np.abs(e_rad),95)*1e3:5.1f}, rms={np.sqrt(np.mean(e_rad**2))*1e3:5.1f}")
    print(f"  横向(左右)残差 (mm): med={np.median(np.abs(e_lat))*1e3:5.1f}, p95={np.percentile(np.abs(e_lat),95)*1e3:5.1f}, rms={np.sqrt(np.mean(e_lat**2))*1e3:5.1f}")
    print(f"  Z轴(高度)残差  (mm): med={np.median(np.abs(ez))*1e3:5.1f}, p95={np.percentile(np.abs(ez),95)*1e3:5.1f}, rms={np.sqrt(np.mean(ez**2))*1e3:5.1f}")
    print(f"  Yaw 残差      (deg): med={np.degrees(np.median(np.abs(eyaw))):5.2f}, p95={np.degrees(np.percentile(np.abs(eyaw),95)):5.2f}, rms={np.degrees(np.sqrt(np.mean(eyaw**2))):5.2f}")

    r1, r2, dz1, vyaw = st_m[:, 8], st_m[:, 9], st_m[:, 10], st_m[:, 7]
    v_xy = np.hypot(st_m[:, 1], st_m[:, 3])
    print("\n=== 4. 速度 / 自转 / 半径 ===")
    print(f"  v_xy  (m/s):  med={np.median(v_xy):.3f}, p95={np.percentile(v_xy,95):.3f}, max={np.max(v_xy):.3f}")
    print(f"  |vyaw|(rad/s): med={np.median(np.abs(vyaw)):.3f}, p90={np.percentile(np.abs(vyaw),90):.3f}, max={np.max(np.abs(vyaw)):.3f}")
    print(f"  r1    (m):    med={np.median(r1):.3f} [{np.min(r1):.3f}~{np.max(r1):.3f}], 顶0.30比例={100*np.mean(r1>=0.299):.1f}%")
    print(f"  r2    (m):    med={np.median(r2):.3f} [{np.min(r2):.3f}~{np.max(r2):.3f}], dz1_std={np.std(dz1)*1e3:.1f}mm")

    # Detect yaw flips / jumps and estimate raw PnP noise
    idx_m = np.where(mask)[0]
    consec = np.where((np.diff(idx_m) == 1) & (dt[idx_m[1:]] < 0.03))[0]
    if len(consec) > 5:
        i0, i1 = idx_m[consec], idx_m[consec + 1]
        dyaw_m = np.arctan2(np.sin(meas[i1, 3] - meas[i0, 3]), np.cos(meas[i1, 3] - meas[i0, 3]))
        jumps = np.sum(np.abs(dyaw_m) > 0.7)
        print(f"\n=== 5. 观测稳定性 ===")
        print(f"  单帧 |Δmeas_yaw| > 40° 跳变/翻转次数: {int(jumps)}")

    triples = np.where((np.diff(idx_m[:-1]) == 1) & (np.diff(idx_m[1:]) == 1))[0]
    if len(triples) > 20:
        t0, t1, t2 = idx_m[triples], idx_m[triples + 1], idx_m[triples + 2]
        dy1 = np.arctan2(np.sin(meas[t1, 3] - meas[t0, 3]), np.cos(meas[t1, 3] - meas[t0, 3]))
        dy2 = np.arctan2(np.sin(meas[t2, 3] - meas[t1, 3]), np.cos(meas[t2, 3] - meas[t1, 3]))
        good = (np.abs(dy1) < 0.5) & (np.abs(dy2) < 0.5) & (dt[t1] < 0.03) & (dt[t2] < 0.03)
        if np.sum(good) > 20:
            ddx = meas[t2[good], 0] - 2 * meas[t1[good], 0] + meas[t0[good], 0]
            ddy = meas[t2[good], 1] - 2 * meas[t1[good], 1] + meas[t0[good], 1]
            ddz = meas[t2[good], 2] - 2 * meas[t1[good], 2] + meas[t0[good], 2]
            ddyaw = dy2[good] - dy1[good]
            scale = 0.6745 * np.sqrt(6.0)
            sx, sy, sz, syaw = (np.median(np.abs(v)) / scale for v in (ddx, ddy, ddz, ddyaw))
            print(
                f"  PnP 白噪声估计 (二阶差分 MAD): "
                f"σ_x={sx*1e3:.2f}mm, σ_y={sy*1e3:.2f}mm, σ_z={sz*1e3:.2f}mm, σ_yaw={np.degrees(syaw):.2f}°"
            )

    if plot_path:
        import matplotlib
        matplotlib.use("Agg")
        import matplotlib.pyplot as plt

        t_m = t[mask]
        fig, axes = plt.subplots(5, 1, figsize=(14, 12), sharex=True)
        axes[0].plot(t, tstate, lw=0.8, label="tracker_state (0=L,1=D,2=T,3=TL)")
        axes[0].plot(t, tracking * 2.5, lw=0.7, alpha=0.7, label="tracking * 2.5")
        axes[0].legend(loc="upper right")
        axes[0].set_ylabel("State")

        axes[1].plot(t_m, e_rad * 1e3, ".", ms=1.5, label="radial err (mm)")
        axes[1].plot(t_m, e_lat * 1e3, ".", ms=1.5, label="lateral err (mm)")
        axes[1].plot(t_m, ez * 1e3, ".", ms=1.5, label="z err (mm)")
        axes[1].set_ylim(-200, 200)
        axes[1].legend(loc="upper right")
        axes[1].set_ylabel("Pos Err (mm)")

        axes[2].plot(t_m, np.degrees(me_m[:, 3]), ".", ms=1.2, alpha=0.5, label="meas yaw (deg)")
        axes[2].plot(t_m, np.degrees(st_m[:, 6]), "-", lw=0.9, label="state yaw (deg)")
        axes[2].legend(loc="upper right")
        axes[2].set_ylabel("Yaw (deg)")

        axes[3].plot(t_m, vyaw, lw=0.9, label="v_yaw (rad/s)")
        axes[3].plot(t_m, v_xy, lw=0.9, label="v_xy (m/s)")
        axes[3].legend(loc="upper right")
        axes[3].set_ylabel("Vel")

        axes[4].plot(t_m, np.minimum(nis_m, 30.0), ".", ms=1.5, label="NIS (clipped at 30)")
        axes[4].axhline(9.49, color="r", ls="--", lw=0.8, label="9.49 (chi2 95%)")
        axes[4].axhline(4.0, color="g", ls=":", lw=0.8, label="4.0 (ideal mean)")
        axes[4].legend(loc="upper right")
        axes[4].set_ylabel("NIS")
        axes[4].set_xlabel("Time (s)")

        fig.suptitle(f"AutoAim Estimator Analysis: {files[0].parent.name}")
        fig.tight_layout()
        fig.savefig(plot_path, dpi=140)
        print(f"\n[PLOT] 已保存到: {plot_path}")


def main() -> None:
    parser = argparse.ArgumentParser(description="Analyze AutoAim EstimatorRecorder MCAP files.")
    parser.add_argument("path", nargs="?", default=None, help="MCAP file or session dir (default: latest session)")
    parser.add_argument("--plot", default=None, help="Optional output PNG path for diagnostic plots")
    args = parser.parse_args()
    files = resolve_inputs(args.path)
    analyze(files, args.plot)


if __name__ == "__main__":
    main()
