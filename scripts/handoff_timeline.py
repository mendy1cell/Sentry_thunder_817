#!/usr/bin/env python3
"""Record and summarise the rear->front handoff from the two AutoAim shm regions.

Needs hardware_bridge + AutoAim running (reads /dev/shm/sentry_b2v and /sentry_v2b read-only).

  python3 scripts/handoff_timeline.py run 300      # record 300 s, then print the report
  python3 scripts/handoff_timeline.py report FILE  # re-print the report of a saved CSV

Host command classes (0xA5 bits): R = rear guide (tracking=1, allow_fire=0),
F = front lock (tracking=1, allow_fire=1), N = no target (tracking=0).
For every R ... F sequence the report shows how long the gimbal needed to arrive,
how long the host sent no front lock afterwards (gap), and how the big yaw moved in that gap.
"""
import csv
import math
import mmap
import os
import struct
import sys
import time

B2V, V2B = "/dev/shm/sentry_b2v", "/dev/shm/sentry_v2b"
RING_COUNT_OFF, SLOT0, SLOT_SZ = 64, 128, 72


def open_ro(path):
    fd = os.open(path, os.O_RDONLY)
    try:
        return mmap.mmap(fd, 0, prot=mmap.PROT_READ), os.fstat(fd).st_ino
    finally:
        os.close(fd)


def deg(x):
    return math.degrees(x)


def angdiff(a, b):
    return (a - b + 180.0) % 360.0 - 180.0


def record(seconds, out):
    b2v, ino_b = open_ro(B2V)
    v2b, ino_v = open_ro(V2B)
    t0 = time.monotonic_ns()
    cursor = struct.unpack_from("<Q", b2v, RING_COUNT_OFF)[0]
    rows, last_sig, last_g, last_cmd_id = [], None, 0, None
    end = t0 + int(seconds * 1e9)
    while time.monotonic_ns() < end:
        now = time.monotonic_ns()
        count = struct.unpack_from("<Q", b2v, RING_COUNT_OFF)[0]
        if count - cursor >= 64:
            cursor = count - 63
        while cursor < count:
            cursor += 1
            off = SLOT0 + (cursor % 64) * SLOT_SZ
            seq1 = struct.unpack_from("<I", b2v, off)[0]
            idx, rx_mono = struct.unpack_from("<QQ", b2v, off + 8)
            if seq1 & 1 or idx != cursor:
                continue
            small_abs, big_abs = struct.unpack_from("<ff", b2v, off + 8 + 44)
            source = struct.unpack_from("<I", b2v, off + 8 + 60)[0]
            if source == 0x5E and rx_mono - last_g >= 8_000_000:
                last_g = rx_mono
                rows.append(((rx_mono - t0) / 1e9, "G", 0, 0, "", "", deg(big_abs), deg(small_abs), "", ""))
        seq = struct.unpack_from("<I", v2b, 64)[0]
        cmd_id, _stamp, kind, bits = struct.unpack_from("<QQBB", v2b, 72)
        f = struct.unpack_from("<12f", v2b, 96)
        if not seq & 1 and cmd_id != last_cmd_id:
            last_cmd_id = cmd_id
            tracking = (bits & 1) if kind == 1 else 0
            allow = ((bits >> 1) & 1) if kind == 1 else 0
            sig = (tracking, allow)
            if sig != last_sig:
                last_sig = sig
                rows.append(((now - t0) / 1e9, "C", tracking, allow, deg(f[3]), cmd_id, "", "", "", ""))
        time.sleep(0.0004)
        if os.stat(B2V).st_ino != ino_b or os.stat(V2B).st_ino != ino_v:
            print("shm region was recreated (bridge restarted), stopping", file=sys.stderr)
            break
    with open(out, "w", newline="") as fh:
        w = csv.writer(fh)
        w.writerow(["t", "kind", "tracking", "allow_fire", "cmd_yaw_deg", "cmd_id", "big_deg", "small_deg", "", ""])
        w.writerows(rows)
    return out


def report(path):
    with open(path) as fh:
        rd = list(csv.DictReader(fh))
    cmds = [(float(r["t"]), "R" if (r["tracking"], r["allow_fire"]) == ("1", "0")
             else "F" if (r["tracking"], r["allow_fire"]) == ("1", "1") else "N",
             float(r["cmd_yaw_deg"]) if r["cmd_yaw_deg"] else 0.0) for r in rd if r["kind"] == "C"]
    gim = [(float(r["t"]), float(r["big_deg"]), float(r["small_deg"])) for r in rd if r["kind"] == "G"]
    if not gim:
        print("no 0x5E gimbal samples recorded: is the MCU link up?")
        return
    if not cmds:
        print("no host command changes recorded: nothing was tracked during the window")
        return

    def at(t):
        best = min(gim, key=lambda g: abs(g[0] - t))
        return best

    segs = [(cmds[i][0], cmds[i + 1][0] if i + 1 < len(cmds) else gim[-1][0], cmds[i][1], cmds[i][2])
            for i in range(len(cmds))]
    n = 0
    for i, (ts, te, cls, yaw) in enumerate(segs):
        if cls != "R" or (i > 0 and segs[i - 1][2] == "R"):
            continue
        # merge consecutive R, then find the next F within 4 s
        j = i
        while j + 1 < len(segs) and segs[j + 1][2] == "R":
            j += 1
        r_end, r_yaw = segs[j][1], segs[j][3]
        nxt = next((s for s in segs[j + 1:] if s[0] - r_end < 4.0 and s[2] == "F"), None)
        n += 1
        b_start = at(ts)[1]
        arrive = next((g[0] for g in gim if g[0] >= ts and abs(angdiff(g[1], r_yaw)) <= 5.0), None)
        print(f"--- handoff #{n} at t={ts:.2f}s  big_yaw {b_start:.0f} deg -> target {r_yaw:.0f} deg")
        print(f"  rear guide sent for {r_end - ts:.2f}s; gimbal within 5 deg of target after "
              f"{(arrive - ts) if arrive else float('nan'):.2f}s")
        if nxt is None:
            print("  no front lock followed within 4 s")
            continue
        f_start = nxt[0]
        gap = f_start - r_end
        gap_pts = [g for g in gim if r_end <= g[0] <= f_start]
        vmax = 0.0
        for a, b in zip(gap_pts, gap_pts[1:]):
            if b[0] - a[0] > 1e-3:
                vmax = max(vmax, abs(angdiff(b[1], a[1])) / (b[0] - a[0]))
        drift = angdiff(at(f_start)[1], at(r_end)[1])
        print(f"  host sent no front lock for {gap:.2f}s after the rear guide ended; "
              f"big yaw moved {drift:+.1f} deg in that gap (max {vmax:.0f} deg/s)")
        print("  after front lock: " + "  ".join(
            f"+{d:.1f}s big={at(f_start + d)[1]:.1f} small={at(f_start + d)[2]:.1f}" for d in (0.0, 0.1, 0.2, 0.4)))
    if n == 0:
        print("no rear handoff (tracking=1, allow_fire=0) seen in the recording")


if __name__ == "__main__":
    if len(sys.argv) >= 3 and sys.argv[1] == "run":
        out = f"/tmp/handoff_{time.strftime('%H%M%S')}.csv"
        print(f"recording {sys.argv[2]} s -> {out}", flush=True)
        report(record(float(sys.argv[2]), out))
    elif len(sys.argv) >= 3 and sys.argv[1] == "report":
        report(sys.argv[2])
    else:
        print(__doc__)
