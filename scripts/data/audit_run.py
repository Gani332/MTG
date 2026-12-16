#!/usr/bin/env python3
"""Audit a copied fleet recording before it is used or published: catch drops, stalls, clock faults and bad data.

    python3 scripts/data/audit_run.py RUN_DIR [--manifest supervisor_manifest.json] [--out DIR] [--robots ...] [--jobs 4]

RUN_DIR is a run in the archive layout: RUN_DIR/recording/<robot>/{sensors/*.mcap, metadata.yaml, events.jsonl,
resources.jsonl, readiness.json, recorder.log, external_imu.log}. Run it on the laptop after the transfer, never on
a robot (it decodes every message; a 2 GB Pi swaps). Writes <out>/audit.json and <out>/AUDIT.md (default out:
RUN_DIR/audit).

Every stream check uses the scored interval: the supervisor's record phase (events.jsonl: first "record" -> "done"),
so recorder pre- and post-roll are not counted. What it checks, per robot:
  integrity   MCAP summary and chunk CRCs readable; message counts match metadata.yaml; recorder stopped cleanly
  streams     colour, depth, both camera_info, IMU, scan, odom, MoCap pose: rate, coverage of the record phase,
              header-stamp gaps (drops/stalls), backward or repeated stamps, and header->receipt latency steps
              (a step means the sensor clock jumped, e.g. the S4 edd57b01 camera clock fault)
  imu         finite samples, gravity magnitude, frozen (repeated identical) samples
  scan        empty scans, room returns per scan, and scan pairs usable for the lidar hand-eye calibration (a weak
              lidar, as agv102/108, gets too few)
  camera      repeated (frozen) colour frames, sampled exposure, sampled depth fill
  mocap       frozen poses, impossible jumps, pivot height/tilt (a re-created Motive asset changes these), and the
              Motive-to-robot yaw offset measured from straight driving: stable over the run, and equal to the
              offset the run manifest used (--manifest) - a mismatch rotates the truth heading
  odom        odometry vs MoCap path length over the record phase (gross scale or stall faults)
  motion      commanded but not moving (stuck robot)
  logs        supervisor holds and sensor faults, readiness gate, recorder warnings, external IMU log, Pi memory,
              disk space and I/O wait during the run
  camera      frames recorded vs camera_info published (reported, not judged), image format and
              intrinsics constant, colour-depth pairing; /tf_static holds the lidar, IMU and camera frames
  more        IMU saturation, odometry turned angle vs MoCap, odometry serial checksum errors, driver errors, and a
              rate ceiling on every stream (a second publisher over the shared DDS domain)
Run level: every manifest robot present, common record interval, same driver/firmware versions, camera clock settings
and static transforms on every robot, robot clocks consistent against the MoCap clock, closest approach of two robots.
Every check is PASS, WARN or FAIL (thresholds below). FAIL = data corrupted or unusable: fix or exclude before use.
WARN = degraded but usable, or the run was unhealthy: note it, and fix the cause before a big run.
Exit status 1 if anything FAILs, else 0.
"""
import argparse
import json
import math
import re
import struct
import sys
import zlib
from concurrent.futures import ProcessPoolExecutor
from pathlib import Path

import numpy as np

PASS, WARN, FAIL = "PASS", "WARN", "FAIL"
RANK = {PASS: 0, WARN: 1, FAIL: 2}

# Thresholds: (warn, fail) pairs, set from the Dec 2026 runs. Clean runs: camera gaps <= 0.47 s, MoCap gaps <= 0.48 s,
# holds 1-3 s, no clock steps. Known faults that must FAIL: S4 edd57b01 camera clock step (110 ms). Change values here only.
# Camera: 10 Hz recorded is the requirement (Omar, 2026-12-07). Fleet records 74-77% of colour and 84-86% of depth
# frames (camera_info at 15 Hz): reported as information by *_complete, judged only through the rate floor.
RATE_MIN_HZ = {"color": 10, "depth": 10, "color_info": 10, "depth_info": 10, "imu": 200, "scan": 15, "odom": 10, "gt": 100}  # below = FAIL
GAP_S = {"color": (0.5, 1.0), "depth": (0.5, 1.0), "color_info": (0.5, 1.0), "depth_info": (0.5, 1.0),
         "imu": (0.1, 0.5), "scan": (0.3, 1.0), "odom": (0.5, 1.0), "gt": (0.5, 1.0)}   # longest header-stamp gap
RATE_MAX_HZ = {"color": 16.5, "depth": 16.5, "color_info": 16.5, "depth_info": 16.5, "imu": 260, "scan": 20, "odom": 15, "gt": 130}
                              # above = FAIL: a second publisher (another robot's topic over the shared DDS domain, or a duplicate node)
COLOR_DEPTH_PAIRED = (0.80, 0.60) # share of colour frames with a depth frame within half a frame (33 ms) (fewer = worse)
TF_REQUIRED = ("laser_frame", "imu_link")   # child frames /tf_static must hold (plus at least one camera frame)
ODOM_YAW_RATIO = ((0.85, 1.20), (0.70, 1.40))   # odometry / MoCap total turned angle: warn band, fail band
IMU_SAT_FLOOR = (19.0, 4.0)       # accel m/s2, gyro rad/s: >= 3 samples pinned at the axis maximum above this = WARN (saturation)
ODOM_CHECKSUM = (10, 100)         # odometry serial checksum mismatches during record (each one drops a wheel packet)
CLOCK_SPREAD_MS = (20.0, 100.0)   # run level: spread over robots of median (robot receive time - MoCap stamp)
SEPARATION_M = (0.45, 0.30)       # run level: closest MoCap pivot-to-pivot distance of two robots (smaller = worse)
COVER_S = (1.0, 5.0)          # stream starts/ends this late vs the record phase
REPEATED_STAMPS = (0.001, 0.01)   # share of repeated header stamps; any backward stamp FAILs
LATENCY_STEP_S = (0.030, 0.060)   # header->receipt latency step between 2 s windows = a sensor clock jump
GRAVITY = (9.3, 10.3)         # median |accel| m/s2, outside = FAIL
FROZEN_IMU_RUN = 5            # identical consecutive IMU samples = FAIL
SELF_RADIUS_M = 0.30
ROOM_RETURNS = (50, 20)       # median returns beyond the body (>= 0.30 m) per scan (fewer = worse). Dec 3 S1 driving:
                              # healthy ~95, agv108 36, agv102 9. Every robot also has ~33 own-body returns at -60..+60 deg;
                              # a weak lidar loses room returns at every angle (not an obstruction)
EMPTY_SCAN = (0.01, 0.05)
LIDAR_PAIRS = (20, 5)         # usable hand-eye pairs per run (fewer = worse). Depends on where the robot drives as well as
                              # the lidar: healthy robots 29-119 on 7 Dec S1 (agv112 29-44 with 86 room returns/scan); the
                              # calibration pools runs (>= 50 in total). Weak lidars are caught by ROOM_RETURNS.
                              # Pairs as scripts/calibration/lidar_mocap_calib:
LIDAR_PAIR_DT_S, LIDAR_PAIR_EVERY_S, LIDAR_PAIR_MIN_PTS, LIDAR_PAIR_MIN_FRAC = 2.0, 1.0, 40, 0.7   # 2 s apart, every 1 s,
LIDAR_MAX_RANGE_M = 8.0       # >= 40 points beyond the body in both scans, ICP inlier fraction >= 0.7
REPEATED_FRAMES = (0.01, 0.05)    # share of colour frames identical to the previous one
EXPOSURE = (20, 235)          # sampled colour brightness median, outside = WARN (the scene may be dark)
DEPTH_FILL = (0.30, 0.10)     # sampled depth fill median, below
CAMERA_SAMPLE_EVERY = 30
GT_FROZEN_RUN = (25, 120)     # identical consecutive poses (0.2 s / 1 s at 120 Hz)
GT_JUMP_MPS, GT_JUMP_MIN_M, GT_JUMP_DEG = 2.0, 0.03, 20.0   # a jump is >= 3 cm at > 2 m/s, or > 20 deg
GT_JUMPS = (1, 4)             # jump events (steps within 0.5 s merged); a few can be cleaned, many mean a bad asset
GT_Z_SPREAD_M = (0.020, 0.040)    # 5-95% pivot height spread; floor unevenness alone gives ~1 cm
YAW_OFFSET_DEG = (2.0, 5.0)   # measured yaw offset: half vs half, and vs the run manifest
YAW_MIN_SAMPLES = 100         # 20 s of straight driving at 5 Hz before the offset is judged
STRAIGHT_RAD_S = 0.01         # pivot lean on a curve is atan(lever arm x turn rate / speed): < 1 deg below this
ODOM_RATIO = ((0.85, 1.20), (0.70, 1.40))   # odometry / MoCap path length: warn band, fail band
STUCK_S = (2.0, 10.0)         # commanded but not moving
HOLD_S = (5.0, 30.0)          # total supervisor hold time during record (holds pause motion, data stays valid)
SENSOR_FAULTS = (1, 3)        # supervisor sensor-fault events during record
EXT_IMU_STEP_MS = (10.0, 50.0)
MEM_MIN_KB, DISK_MIN_B, IOWAIT_MAX = 150_000, 2 * 10**9, 0.20   # Pi resources: WARN only (effects show in the streams)


def above(v, wf):
    """Level for a value where higher is worse, against a (warn, fail) pair: WARN at > warn, FAIL at > fail."""
    return FAIL if v > wf[1] else WARN if v > wf[0] else PASS


def below(v, wf):
    """Level for a value where lower is worse, against a (warn, fail) pair: WARN at < warn, FAIL at < fail."""
    return FAIL if v < wf[1] else WARN if v < wf[0] else PASS


def band(v, bands):
    """Level for a ratio against ((pass lo, pass hi), (fail lo, fail hi)): outside the fail band = FAIL."""
    (a, b), (c, d) = bands
    return PASS if a <= v <= b else WARN if c <= v <= d else FAIL


def worst(*levels):
    return max(levels, key=RANK.get)


TOPICS = {
    "/camera/color/image_raw": "color", "/camera/depth/image_rect_raw": "depth",
    "/camera/color/camera_info": "color_info", "/camera/depth/camera_info": "depth_info",
    "/imu": "imu", "/scan": "scan", "/odom": "odom",
}


class Cdr:
    """Minimal little-endian CDR reader (alignment relative to the 4-byte encapsulation header)."""
    def __init__(self, b):
        self.b, self.o = b, 4

    def align(self, n):
        self.o += (-(self.o - 4)) % n

    def u32(self):
        self.align(4); v = struct.unpack_from("<I", self.b, self.o)[0]; self.o += 4; return v

    def i32(self):
        self.align(4); v = struct.unpack_from("<i", self.b, self.o)[0]; self.o += 4; return v

    def f32(self, n=1):
        self.align(4); v = struct.unpack_from(f"<{n}f", self.b, self.o); self.o += 4 * n; return v

    def f64(self, n=1):
        self.align(8); v = struct.unpack_from(f"<{n}d", self.b, self.o); self.o += 8 * n; return v

    def string(self):
        n = self.u32(); s = self.b[self.o:self.o + n - 1].decode(errors="replace"); self.o += n; return s

    def stamp(self):
        sec = self.i32(); ns = self.u32(); return sec * 10**9 + ns

    def header(self):
        t = self.stamp(); self.string(); return t


def item(check, level, message, **extra):
    return {"check": check, "level": level, "message": message, **extra}


def record_window(rdir):
    ev = [json.loads(l) for l in open(rdir / "events.jsonl") if l.strip()] if (rdir / "events.jsonl").is_file() else []
    rec = [e["epoch"] for e in ev if e.get("phase") == "record"]
    done = [e["epoch"] for e in ev if e.get("phase") == "done"]
    if rec and done:
        return int(rec[0] * 1e9), int(done[0] * 1e9), ev
    return None, None, ev


def gaps_and_order(t):
    d = np.diff(t)
    return (float(d.max() / 1e9) if len(d) else math.inf, int((d < 0).sum()), int((d == 0).sum()),
            int((d > 0.25e9).sum()), int((d > 0.5e9).sum()))


def latency_steps(t_hdr, t_log):
    lat = (t_log - t_hdr) / 1e9
    if len(lat) < 10:
        return float("nan"), float("nan"), 0, 0.0
    w = ((t_hdr - t_hdr[0]) // 2_000_000_000).astype(int)
    med = np.array([np.median(lat[w == k]) for k in np.unique(w)])
    steps = np.abs(np.diff(med))
    return float(np.median(lat)), float(np.percentile(lat, 99)), int((steps > LATENCY_STEP_S[0]).sum()), float(steps.max() if len(steps) else 0)


def stream_checks(name, t_hdr, t_log, w0, w1):
    out = []
    if len(t_hdr) == 0:
        return [item(f"{name}", FAIL, "no messages")]
    hz_min, gap = RATE_MIN_HZ[name], GAP_S[name]
    inw = (t_hdr >= w0) & (t_hdr <= w1) if w0 else np.ones(len(t_hdr), bool)
    th, tl = t_hdr[inw], t_log[inw]
    span = ((w1 - w0) if w0 else (t_hdr[-1] - t_hdr[0])) / 1e9
    hz = len(th) / span if span > 0 else 0.0
    out.append(item(f"{name}_rate", FAIL if hz < hz_min or hz > RATE_MAX_HZ[name] else PASS,
                    f"{hz:.1f} Hz (fail below {hz_min} or above {RATE_MAX_HZ[name]}: a second publisher); {len(th)} msgs", hz=hz))
    if w0:
        late = max((t_hdr[0] - w0) / 1e9, (w1 - t_hdr[-1]) / 1e9)
        out.append(item(f"{name}_coverage", above(late, COVER_S),
                        f"first {(t_hdr[0]-w0)/1e9:+.2f} s, last {(t_hdr[-1]-w1)/1e9:+.2f} s vs record phase (warn {COVER_S[0]}, fail {COVER_S[1]} s)"))
    gmax, back, rep, n25, n50 = gaps_and_order(th)
    out.append(item(f"{name}_gaps", above(gmax, gap),
                    f"max header gap {gmax:.3f} s (warn {gap[0]}, fail {gap[1]}); gaps >0.25 s: {n25}, >0.5 s: {n50}",
                    max_gap_s=gmax, gaps_over_250ms=n25, gaps_over_500ms=n50))
    out.append(item(f"{name}_stamp_order", FAIL if back else above(rep / max(len(th), 1), REPEATED_STAMPS),
                    f"backward stamps {back} (fail > 0), repeated stamps {rep} (warn {REPEATED_STAMPS[0]:.1%}, fail {REPEATED_STAMPS[1]:.0%})"))
    med, p99, nsteps, big = latency_steps(th, tl)
    out.append(item(f"{name}_clock", above(big, LATENCY_STEP_S), f"header->receipt latency median {med*1000:.1f} ms, p99 {p99*1000:.1f} ms; "
                    f"steps >{LATENCY_STEP_S[0]*1000:.0f} ms between 2 s windows: {nsteps}; largest {big*1000:.1f} ms "
                    f"(warn {LATENCY_STEP_S[0]*1000:.0f}, fail {LATENCY_STEP_S[1]*1000:.0f})",
                    latency_median_ms=med * 1000, latency_steps=nsteps))
    return out


def audit_robot(args):
    rdir, robot, offset = args
    from mcap.reader import make_reader
    res = []
    w0, w1, events = record_window(rdir)
    if w0 is None:
        res.append(item("record_phase", FAIL, "no record/done phase in events.jsonl; streams checked over the whole bag"))
    else:
        res.append(item("record_phase", PASS, f"{(w1-w0)/1e9:.1f} s", start_ns=w0, end_ns=w1))
    bags = sorted(b for b in (rdir / "sensors").glob("*.mcap") if not b.name.startswith("._"))   # skip macOS AppleDouble files (exFAT archive)
    if not bags:
        return robot, [item("bag", FAIL, "no MCAP in sensors/")], {}
    gt_topic = f"/optitrack/rigid_bodies/orkar_{robot}"
    T = {k: ([], []) for k in RATE_MIN_HZ}
    imu, scans_n, scan_empty, self_share, scan_valid, scan_pts = [], 0, 0, [], [], []
    crcs, prev_crc, frozen_color, exposure, fill = 0, None, 0, [], []
    gt, gt_log, odom, cmd, counts = [], [], [], [], {}
    info_hash = {"color_info": set(), "depth_info": set()}; img_fmt = {"color": set(), "depth": set()}; tf_static = {}
    color_i = depth_i = 0
    cmd_topic = None
    for bag in bags:
        try:
            with open(bag, "rb") as fh:
                reader = make_reader(fh, validate_crcs=True)
                summ = reader.get_summary()
                for ch in summ.channels.values():
                    if ch.topic.startswith(f"/{robot}/"):
                        cmd_topic = ch.topic
                for _, ch, m in reader.iter_messages():
                    topic = ch.topic; counts[topic] = counts.get(topic, 0) + 1
                    if topic == "/tf_static":
                        c = Cdr(m.data)
                        for _ in range(c.u32()):
                            c.stamp(); parent = c.string(); child = c.string(); tr = c.f64(3); q = c.f64(4)
                            tf_static[child] = [parent, [round(v, 4) for v in tr], [round(v, 4) for v in q]]
                        continue
                    name = TOPICS.get(topic) or ("gt" if topic == gt_topic else "cmd" if topic == cmd_topic else None)
                    if name is None:
                        continue
                    c = Cdr(m.data)
                    if name == "cmd":
                        v = struct.unpack_from("<6d", m.data, 4); cmd.append((m.log_time, v[0], v[1], v[5])); continue
                    th = c.header(); T[name][0].append(th); T[name][1].append(m.log_time)
                    if name in info_hash:
                        info_hash[name].add(zlib.crc32(m.data[c.o:]))
                    if name == "imu":
                        q = c.f64(4); c.f64(9); g = c.f64(3); c.f64(9); a = c.f64(3)
                        imu.append(g + a)
                    elif name == "scan":
                        amin, amax, inc, tinc, stime, rmin, rmax = c.f32(7); n = c.u32()
                        r = np.frombuffer(m.data, "<f4", n, c.o)
                        ok = np.isfinite(r) & (r >= max(rmin, 0.01)) & (r <= rmax)
                        scans_n += 1; nv = int(ok.sum()); scan_valid.append(nv)
                        if nv == 0:
                            scan_empty += 1
                        else:
                            self_share.append(int((r[ok] >= SELF_RADIUS_M).sum()))
                        k = ok & (r >= SELF_RADIUS_M) & (r <= LIDAR_MAX_RANGE_M); a = amin + inc * np.flatnonzero(k)
                        scan_pts.append((th, np.column_stack([r[k] * np.cos(a), r[k] * np.sin(a)]).astype(np.float32)))
                    elif name == "odom":
                        c.string(); p = c.f64(7); c.f64(36); tw = c.f64(6)
                        odom.append((th, p[0], p[1], math.atan2(2 * (p[6] * p[5] + p[3] * p[4]), 1 - 2 * (p[4] ** 2 + p[5] ** 2)), tw[5]))
                    elif name == "gt":
                        p = c.f64(7); gt.append((th,) + p); gt_log.append(m.log_time)
                    elif name in ("color", "depth"):
                        h = c.u32(); w = c.u32(); enc = c.string(); c.o += 1; step = c.u32(); n = c.u32()
                        img_fmt[name].add((h, w, enc))
                        data = m.data[c.o:c.o + n]
                        if name == "color":
                            crc = zlib.crc32(data)
                            if crc == prev_crc:
                                frozen_color += 1
                            prev_crc = crc
                            if color_i % CAMERA_SAMPLE_EVERY == 0:
                                exposure.append(float(np.frombuffer(data, np.uint8)[::97].mean()))
                            color_i += 1
                        else:
                            if depth_i % CAMERA_SAMPLE_EVERY == 0:
                                fill.append(float((np.frombuffer(data, "<u2") > 0).mean()))
                            depth_i += 1
                crcs += 1
        except Exception as e:   # unreadable bag or CRC error
            res.append(item("integrity", FAIL, f"{bag.name}: {type(e).__name__}: {str(e)[:150]}"))
    if crcs == len(bags):
        res.append(item("integrity", PASS, f"{len(bags)} MCAP file(s) read end to end with chunk CRCs checked"))
    meta = rdir / "sensors/metadata.yaml"
    if meta.is_file():
        txt = meta.read_text(); bad = []
        for tname, cnt in re.findall(r"name: (\S+)\n(?:.*\n)*?\s+message_count: (\d+)", txt):
            if counts.get(tname, 0) != int(cnt):
                bad.append(f"{tname} {counts.get(tname, 0)}/{cnt}")
        res.append(item("metadata_counts", FAIL if bad else PASS, "; ".join(bad) or "every topic count matches metadata.yaml"))
    else:
        res.append(item("metadata_counts", FAIL, "metadata.yaml missing"))
    for name in RATE_MIN_HZ:
        if name in ("color_info", "depth_info") and not T[name][0]:
            continue
        res += stream_checks(name, np.array(T[name][0], np.int64), np.array(T[name][1], np.int64), w0, w1)
    stats = {}
    # IMU payload
    if imu:
        A = np.array(imu); fin = np.isfinite(A).all(1)
        an = np.linalg.norm(A[fin, 3:], axis=1); g = float(np.median(an))
        same = np.all(np.diff(A, axis=0) == 0, axis=1); run = longest_run(same)
        bad = (~fin).any() or not (GRAVITY[0] <= g <= GRAVITY[1]) or run >= FROZEN_IMU_RUN
        sat = []
        for k, floor in zip(range(6), [IMU_SAT_FLOOR[1]] * 3 + [IMU_SAT_FLOOR[0]] * 3):
            v = np.abs(A[fin, k]); mx = float(v.max()) if len(v) else 0.0
            if mx >= floor and int((v >= mx).sum()) >= 3:
                sat.append(f"{'gyro' if k < 3 else 'accel'} {'xyz'[k % 3]} pinned at {mx:.1f}")
        res.append(item("imu_saturation", WARN if sat else PASS, "; ".join(sat) or
                        f"no axis pinned at its maximum above {IMU_SAT_FLOOR[0]} m/s2 / {IMU_SAT_FLOOR[1]} rad/s"))
        res.append(item("imu_payload", FAIL if bad else PASS, f"non-finite {int((~fin).sum())} (max 0); |accel| median "
                        f"{g:.2f} m/s2 ({GRAVITY[0]}-{GRAVITY[1]}); longest identical run {run} (max {FROZEN_IMU_RUN - 1})"))
    # scan payload
    if scans_n:
        e = scan_empty / scans_n; s = int(np.median(self_share)) if self_share else 0
        res.append(item("scan_payload", worst(above(e, EMPTY_SCAN), below(s, ROOM_RETURNS)),
                        f"empty scans {e:.1%} (warn {EMPTY_SCAN[0]:.0%}, fail {EMPTY_SCAN[1]:.0%}); median room returns (>= {SELF_RADIUS_M} m) "
                        f"per scan {s} (warn < {ROOM_RETURNS[0]}, fail < {ROOM_RETURNS[1]}: a weak or dirty lidar); median valid returns {int(np.median(scan_valid))}"))
        stats["scan_room_returns"] = s
    if scan_pts and gt:
        res.append(lidar_pairs_check(scan_pts, np.array(gt), w0, w1, stats))
    res += camera_checks(T, info_hash, img_fmt, w0, w1, stats)
    res.append(tf_check(tf_static, stats))
    # camera payload
    if color_i:
        ex = float(np.median(exposure)) if exposure else float("nan")
        lvl = worst(above(frozen_color / color_i, REPEATED_FRAMES), PASS if EXPOSURE[0] <= ex <= EXPOSURE[1] else WARN)
        res.append(item("color_payload", lvl, f"repeated identical frames {frozen_color}/{color_i} "
                        f"(warn {REPEATED_FRAMES[0]:.0%}, fail {REPEATED_FRAMES[1]:.0%}); sampled brightness median {ex:.0f}/255 ({EXPOSURE[0]}-{EXPOSURE[1]})"))
    if depth_i:
        f = float(np.median(fill)); res.append(item("depth_payload", above(-f, (-DEPTH_FILL[0], -DEPTH_FILL[1])),
                                                    f"sampled depth fill median {f:.0%} (warn < {DEPTH_FILL[0]:.0%}, fail < {DEPTH_FILL[1]:.0%})"))
    # MoCap
    if gt:
        res += gt_checks(np.array(gt), w0, w1, stats, offset)
    # odometry vs MoCap
    if gt and odom:
        res.append(odom_check(np.array(odom), np.array(gt), w0, w1))
        res.append(odom_yaw_check(np.array(odom), np.array(gt), w0, w1))
    if gt:
        G = np.array(gt); L = np.array(gt_log, np.int64); k = (G[:, 0] >= w0) & (G[:, 0] <= w1) if w0 else slice(None)
        stats["gt_receive_minus_stamp_ms"] = float(np.median(L[k] - G[k, 0].astype(np.int64)) / 1e6)
        g = np.arange(G[0, 0], G[-1, 0], 100_000_000)
        stats["_track"] = np.column_stack([g, np.interp(g, G[:, 0], G[:, 1]), np.interp(g, G[:, 0], G[:, 2])])
    if cmd and gt:
        res.append(stuck_check(np.array(cmd), np.array(gt), w0, w1))
    res += log_checks(rdir, events, w0, w1, {i["check"]: i["level"] for i in res})
    res += bringup_checks(rdir, w0, w1, stats)
    return robot, res, stats


def longest_run(mask):
    best = cur = 0
    for v in mask:
        cur = cur + 1 if v else 0; best = max(best, cur)
    return best + 1 if best else 0


def yaw_of(q):
    x, y, z, w = q.T
    return np.arctan2(2 * (w * z + x * y), 1 - 2 * (y * y + z * z))


def gt_checks(G, w0, w1, stats, manifest_offset=None):
    out = []
    if w0:
        G = G[(G[:, 0] >= w0) & (G[:, 0] <= w1)]
    t = G[:, 0]; P = G[:, 1:4]; Q = G[:, 4:8]
    dt = np.diff(t) / 1e9; dp = np.linalg.norm(np.diff(P[:, :2], axis=0), axis=1)
    yaw = yaw_of(Q); dy = np.degrees(np.abs(np.angle(np.exp(1j * np.diff(yaw)))))
    jm = ((dp / np.maximum(dt, 1e-3) > GT_JUMP_MPS) & (dp >= GT_JUMP_MIN_M)) | (dy > GT_JUMP_DEG)
    jt = t[1:][jm]                     # one glitch (out and back) is one event: merge jumps within 0.5 s
    jumps = int(len(jt) and 1 + (np.diff(jt) > 500_000_000).sum())
    same = np.all(np.diff(G[:, 1:], axis=0) == 0, axis=1); run = longest_run(same)
    out.append(item("gt_jumps", above(jumps, (GT_JUMPS[0] - 1, GT_JUMPS[1] - 1)), f"impossible steps (>= {GT_JUMP_MIN_M*100:.0f} cm at > {GT_JUMP_MPS} m/s, or > {GT_JUMP_DEG} deg): {jumps} event(s) (warn {GT_JUMPS[0]}, fail {GT_JUMPS[1]})"
                    + (f"; largest {dp[jm].max()*100:.1f} cm / {dy[jm].max():.1f} deg" if jumps else "")))
    out.append(item("gt_frozen", above(run, (GT_FROZEN_RUN[0] - 1, GT_FROZEN_RUN[1] - 1)), f"longest run of identical poses {run} (warn {GT_FROZEN_RUN[0]}, fail {GT_FROZEN_RUN[1]})"))
    z = P[:, 2]; up = np.stack([2 * (Q[:, 0] * Q[:, 2] + Q[:, 3] * Q[:, 1]), 2 * (Q[:, 1] * Q[:, 2] - Q[:, 3] * Q[:, 0]),
                               1 - 2 * (Q[:, 0] ** 2 + Q[:, 1] ** 2)], 1)
    tilt = np.degrees(np.arccos(np.clip(up[:, 2], -1, 1)))
    spread = float(np.percentile(z, 95) - np.percentile(z, 5))
    stats.update(gt_pivot_z_mm=float(np.median(z) * 1000), gt_tilt_deg=float(np.median(tilt)))
    out.append(item("gt_pivot", above(spread, GT_Z_SPREAD_M),
                    f"pivot height {np.median(z)*1000:.1f} mm (5-95% spread {spread*1000:.1f} mm, warn {GT_Z_SPREAD_M[0]*1000:.0f}, fail {GT_Z_SPREAD_M[1]*1000:.0f}), tilt {np.median(tilt):.2f} deg "
                    "(compare across runs: a change means the Motive asset or plate changed)"))
    # yaw offset measured from straight driving: pivot travel direction minus the raw Motive yaw (5 Hz)
    g = np.arange(t[0], t[-1], 200_000_000)
    if len(g) > 20:
        x, y = np.interp(g, t, P[:, 0]), np.interp(g, t, P[:, 1]); yw = np.interp(g, t, np.unwrap(yaw))
        vx, vy, w = np.gradient(x, 0.2), np.gradient(y, 0.2), np.gradient(yw, 0.2)
        k = (np.hypot(vx, vy) > 0.05) & (np.abs(w) < STRAIGHT_RAD_S)
        if k.sum() < YAW_MIN_SAMPLES:
            out.append(item("gt_yaw_offset", PASS, f"only {int(k.sum())} straight-driving samples (need {YAW_MIN_SAMPLES}): offset not measurable in this run"))
        else:
            # Routes include reversing, so travel direction is offset or offset+180: use the axial
            # (doubled-angle) mean, then take the branch most samples sit on (forward driving).
            d = np.angle(np.exp(1j * (np.arctan2(vy, vx)[k] - yw[k])))
            def axial(a):
                m = 0.5 * np.angle(np.mean(np.exp(2j * a)))
                fwd = np.abs(np.angle(np.exp(1j * (a - m)))) < np.pi / 2
                return float(np.degrees(m if fwd.mean() >= 0.5 else m + np.pi)), float(1 - fwd.mean())
            h, rev = axial(d); h = float(np.degrees(np.angle(np.exp(1j * np.radians(h)))))
            half = np.arange(len(d)) < len(d) // 2
            h1, h2 = (axial(d[m])[0] for m in (half, ~half))
            h1, h2 = (float(np.degrees(np.angle(np.exp(1j * np.radians(v))))) for v in (h1, h2))
            stats.update(gt_yaw_offset_measured_deg=h, gt_yaw_offset_halves_deg=[h1, h2], gt_reversing_fraction=rev)
            msg = f"measured {h:+.1f} deg from {len(d)} straight samples ({rev:.0%} reversing; halves {h1:+.1f} / {h2:+.1f}, compared mod 180)"
            dh = float(np.degrees(np.angle(np.exp(2j * np.radians(h1 - h2))))) / 2
            lvl = above(abs(dh), YAW_OFFSET_DEG)
            msg += f" (halves differ: warn {YAW_OFFSET_DEG[0]}, fail {YAW_OFFSET_DEG[1]} deg)"
            if manifest_offset is not None:
                diff = float(np.degrees(np.angle(np.exp(1j * np.radians(h - manifest_offset)))))
                if rev > 0.2 and abs(diff) > 90:   # much reversing: forward is ambiguous, compare mod 180
                    diff = float(np.degrees(np.angle(np.exp(2j * np.radians(diff))))) / 2
                msg += f"; run manifest {manifest_offset:+.1f} deg, difference {diff:+.1f} deg"
                stats["gt_yaw_offset_vs_manifest_deg"] = diff
                msg += f" (warn {YAW_OFFSET_DEG[0]}, fail {YAW_OFFSET_DEG[1]} deg)"
                lvl = worst(lvl, above(abs(diff), YAW_OFFSET_DEG))
                if abs(diff) > YAW_OFFSET_DEG[0]:
                    msg += ": the truth heading is off by this, or the robot crabs"
            else:
                msg += "; no --manifest given, not compared with the offset the run used"
            out.append(item("gt_yaw_offset", lvl, msg))
    return out


def path_len(t, xy, g):
    x, y = np.interp(g, t, xy[:, 0]), np.interp(g, t, xy[:, 1])
    return float(np.hypot(np.diff(x), np.diff(y)).sum())


def lidar_pairs_check(scans, G, w0, w1, stats):
    """Scan pairs usable for the lidar hand-eye calibration: 2 s apart, robot moved >= 3 cm or 3 deg (MoCap),
    >= 40 points beyond the body in both scans, and ICP between them converges (inlier fraction >= 0.7)."""
    sys.path.insert(0, str(Path(__file__).resolve().parents[2] / "publication"))
    from pipeline.lidar import icp
    st = np.array([t for t, _ in scans], np.int64)
    if w0:
        keep = (st >= w0) & (st <= w1); st = st[keep]; scans = [p for (_, p), k in zip(scans, keep) if k]
    else:
        scans = [p for _, p in scans]
    tg, yaw = G[:, 0], np.unwrap(yaw_of(G[:, 4:8]))
    npts = np.array([len(p) for p in scans])
    cand = good = 0
    for tc in np.arange(st[0], st[-1] - LIDAR_PAIR_DT_S * 1e9, LIDAR_PAIR_EVERY_S * 1e9) if len(st) else []:
        i = int(np.argmin(np.abs(st - tc))); j = int(np.argmin(np.abs(st - (tc + LIDAR_PAIR_DT_S * 1e9))))
        if abs(st[i] - tc) > 75_000_000 or abs(st[j] - tc - LIDAR_PAIR_DT_S * 1e9) > 75_000_000:
            continue
        a = [np.interp(st[[i, j]], tg, G[:, 1]), np.interp(st[[i, j]], tg, G[:, 2]), np.interp(st[[i, j]], tg, yaw)]
        dth = float(a[2][1] - a[2][0])
        if math.hypot(a[0][1] - a[0][0], a[1][1] - a[1][0]) < 0.03 and abs(dth) < math.radians(3):
            continue
        cand += 1
        if npts[i] < LIDAR_PAIR_MIN_PTS or npts[j] < LIDAR_PAIR_MIN_PTS:
            continue
        # the lidar may be mounted mirrored (beam order): accept the pair if ICP converges for either sign of the turn
        if max(icp(scans[j].astype(float), scans[i].astype(float), [0, 0, s * dth])[1] for s in (1, -1)) >= LIDAR_PAIR_MIN_FRAC:
            good += 1
    med = int(np.median(npts)) if len(npts) else 0
    stats.update(lidar_pairs=good, lidar_pair_candidates=cand, lidar_points_beyond_body_median=med)
    msg = (f"{good} usable hand-eye pairs of {cand} moving pairs (warn < {LIDAR_PAIRS[0]}, fail < {LIDAR_PAIRS[1]}); "
           f"median points beyond the body per scan {med} (pair needs {LIDAR_PAIR_MIN_PTS})")
    if cand < LIDAR_PAIRS[0]:
        return item("lidar_pairs", PASS, msg + ": too little motion to judge")
    return item("lidar_pairs", FAIL if good < LIDAR_PAIRS[1] else WARN if good < LIDAR_PAIRS[0] else PASS, msg)


def camera_checks(T, info_hash, img_fmt, w0, w1, stats):
    out = []
    def inwin(name):
        t = np.array(T[name][0], np.int64)
        return t[(t >= w0) & (t <= w1)] if w0 and len(t) else t
    for cam in ("color", "depth"):
        img, info = inwin(cam), inwin(f"{cam}_info")
        if len(info):
            r = len(img) / len(info); stats[f"{cam}_complete"] = r
            out.append(item(f"{cam}_complete", PASS,
                            f"{len(img)} images for {len(info)} camera_info = {r:.0%} of published frames recorded "
                            f"(information only: judged by the {RATE_MIN_HZ[cam]} Hz rate floor)"))
        out.append(item(f"{cam}_format", FAIL if len(img_fmt[cam]) > 1 or len(info_hash[f"{cam}_info"]) > 1 else PASS,
                        f"image size/encoding {sorted(img_fmt[cam])}; distinct camera_info contents "
                        f"{len(info_hash[f'{cam}_info'])} (fail if either changes during the run)"))
    c, d = inwin("color"), inwin("depth")
    if len(c) and len(d):
        j = np.clip(np.searchsorted(d, c), 1, len(d) - 1)
        dt = np.minimum(np.abs(c - d[j - 1]), np.abs(c - d[j])) / 1e6
        share = float((dt <= 33.3).mean()); stats["color_depth_paired"] = share
        out.append(item("color_depth_paired", below(share, COLOR_DEPTH_PAIRED),
                        f"{share:.0%} of colour frames have a depth frame within 33 ms (median offset {np.median(dt):.1f} ms; "
                        f"warn < {COLOR_DEPTH_PAIRED[0]:.0%}, fail < {COLOR_DEPTH_PAIRED[1]:.0%})"))
    return out


def tf_check(tf, stats):
    stats["tf_static"] = tf
    missing = [f for f in TF_REQUIRED if f not in tf] + ([] if any("camera" in f for f in tf) else ["a camera frame"])
    return item("tf_static", FAIL if missing else PASS,
                f"{len(tf)} static transforms ({', '.join(sorted(tf))})" + (f"; missing {', '.join(missing)}" if missing else ""))


def odom_yaw_check(O, G, w0, w1):
    lo, hi = max(O[0, 0], G[0, 0], w0 or 0), min(O[-1, 0], G[-1, 0], w1 or 2**62)
    g = np.arange(lo, hi, 1_000_000_000)
    if len(g) < 10:
        return item("odom_yaw", PASS, "odometry and MoCap overlap < 10 s")
    turned = lambda t, y: float(np.abs(np.diff(np.interp(g, t, np.unwrap(y)))).sum())
    # the pipeline re-integrates odometry from the twist; the /odom pose yaw of the myAGV driver integrates twice the
    # twist (known), so judge the twist and report the pose ratio alongside
    ti = np.concatenate([[0.0], np.cumsum(O[1:, 4] * np.diff(O[:, 0]) / 1e9)])
    tg, to, tp = turned(G[:, 0], yaw_of(G[:, 4:8])), turned(O[:, 0], ti), turned(O[:, 0], O[:, 3])
    if tg < 2 * math.pi:
        return item("odom_yaw", PASS, f"robot turned {math.degrees(tg):.0f} deg in total: too little to judge")
    r = to / tg
    (a, b), (c, d) = ODOM_YAW_RATIO
    return item("odom_yaw", band(r, ODOM_YAW_RATIO), f"integrated odometry twist / MoCap total turned angle {r:.3f} "
                f"(pass {a}-{b}, fail outside {c}-{d}; {math.degrees(to):.0f} / {math.degrees(tg):.0f} deg, 1 s grid); "
                f"/odom pose yaw ratio {tp / tg:.2f} (driver integrates twice the twist: not used)", ratio=r)


def bringup_checks(rdir, w0, w1, stats):
    out = []
    bl = rdir / "bringup.log"
    if not bl.is_file():
        return [item("bringup_log", WARN, "bringup.log missing: software versions and driver errors not checked")]
    txt = re.sub(r"\x1b\[[0-9;]*m", "", bl.read_text(errors="replace"))
    pats = {"realsense_ros": r"RealSense ROS v(\S+)", "librealsense": r"Running with LibRealSense v(\S+)",
            "camera_fw": r"Device FW version: ([\d.]+)", "lidar_driver": r"ROS Driver Version: (\S+)",
            "odom_scales": r"(linear_scale=\S+ lateral_scale=\S+ angular_scale=\S+)"}
    stats["versions"] = {k: (m.group(1) if (m := re.search(v, txt)) else None) for k, v in pats.items()}
    def during(line):
        m = re.search(r"\[(\d{10}\.\d+)\]", line)
        return bool(m) and (not w0 or w0 / 1e9 <= float(m.group(1)) <= w1 / 1e9)
    lines = txt.splitlines()
    cks = sum(1 for l in lines if "checksum mismatch" in l and during(l))
    errs = [l for l in lines if re.search(r"\[(ERROR|FATAL)\]", l) and during(l)]
    out.append(item("odom_serial", above(cks, (ODOM_CHECKSUM[0] - 1, ODOM_CHECKSUM[1] - 1)),
                    f"{cks} odometry serial checksum mismatch(es) during record (warn {ODOM_CHECKSUM[0]}, fail {ODOM_CHECKSUM[1]})"))
    out.append(item("bringup_errors", WARN if errs else PASS, f"{len(errs)} driver ERROR/FATAL line(s) during record"
                    + (f"; first: {errs[0][:140]}" if errs else "")))
    return out


def odom_check(O, G, w0, w1):
    lo, hi = max(O[0, 0], G[0, 0], w0 or 0), min(O[-1, 0], G[-1, 0], w1 or 2**62)
    g = np.arange(lo, hi, 1_000_000_000)
    if len(g) < 10:
        return item("odom_vs_gt", FAIL, "odometry and MoCap overlap < 10 s")
    lg, lo_ = path_len(G[:, 0], G[:, 1:3], g), path_len(O[:, 0], O[:, 1:3], g)
    if lg < 1.0:
        return item("odom_vs_gt", PASS, f"robot moved {lg:.2f} m (static run)")
    r = lo_ / lg
    (w0_, w1_), (f0, f1) = ODOM_RATIO
    lvl = PASS if w0_ <= r <= w1_ else WARN if f0 <= r <= f1 else FAIL
    return item("odom_vs_gt", lvl,
                f"odometry / MoCap path length {r:.3f} (pass {w0_}-{w1_}, fail outside {f0}-{f1}; {lo_:.1f} / {lg:.1f} m, 1 s grid)", ratio=r)


def stuck_check(C, G, w0, w1):
    g = np.arange(max(G[0, 0], w0 or 0), min(G[-1, 0], w1 or 2**62), 200_000_000)
    if len(g) < 10:
        return item("stuck", PASS, "too little data")
    x, y = np.interp(g, G[:, 0], G[:, 1]), np.interp(g, G[:, 0], G[:, 2])
    sp = np.hypot(np.gradient(x, 0.2), np.gradient(y, 0.2))
    i = np.clip(np.searchsorted(C[:, 0], g) - 1, 0, len(C) - 1)
    commanded = (np.hypot(C[i, 1], C[i, 2]) > 0.02) & (np.abs(g - C[i, 0]) < 500_000_000)
    stuck = commanded & (sp < 0.01)
    run = longest_run(stuck) * 0.2
    return item("stuck", above(run, STUCK_S), f"longest commanded-but-not-moving spell {run:.1f} s (warn {STUCK_S[0]}, fail {STUCK_S[1]} s)")


FAULT_STREAMS = (("imu", "imu"), ("gt", "gt"), ("pose", "gt"), ("camera", "color"), ("color", "color"),
                 ("depth", "depth"), ("scan", "scan"), ("lidar", "scan"), ("odom", "odom"))


def log_checks(rdir, events, w0, w1, levels=None):
    out = []
    holds = [e for e in events if e.get("phase") == "record" and e.get("state") != "RUNNING"]
    faults = [e for e in events if e.get("phase") == "record" and e.get("sensor_fault")]
    hold_s = 0.0
    for i, e in enumerate(events):
        if e.get("phase") == "record" and e.get("state") != "RUNNING" and i + 1 < len(events):
            hold_s += events[i + 1]["epoch"] - e["epoch"]
    reasons = sorted({e.get("reason") or e.get("state") for e in holds})
    out.append(item("supervisor_holds", above(hold_s, HOLD_S),
                    f"{len(holds)} hold(s), {hold_s:.1f} s total (warn {HOLD_S[0]}, fail {HOLD_S[1]} s)" + (f": {', '.join(reasons)}" if reasons else "")))
    # a supervisor sensor fault is its own monitor going stale (e.g. its callback starved for 0.7 s); it counts only
    # when the recorded stream it names also shows a gap. Faults the bag disproves are reported, not judged.
    levels = levels or {}
    def disproved(text):
        streams = [st for key, st in FAULT_STREAMS if key in text.lower()]
        return bool(streams) and all(levels.get(f"{st}_gaps") == PASS for st in streams)
    real = [e for e in faults if not disproved(e["sensor_fault"])]
    out.append(item("sensor_faults", above(len(real), (SENSOR_FAULTS[0] - 1, SENSOR_FAULTS[1] - 1)),
                    f"{len(real)} sensor-fault event(s) during record backed by a gap in the recorded stream (warn {SENSOR_FAULTS[0]}, "
                    f"fail {SENSOR_FAULTS[1]})" + (f"; {len(faults) - len(real)} more where the bag shows no gap (supervisor monitor only)"
                    if len(faults) > len(real) else "") + (f": {faults[0]['sensor_fault'][:120]}" if faults else "")))
    rj = rdir / "readiness.json"
    if rj.is_file():
        r = json.loads(rj.read_text())
        out.append(item("readiness", PASS if r.get("passed") else FAIL, f"passed {r.get('passed')}, quality {r.get('quality_passed')}; warnings {len(r.get('warnings', []))}"))
    else:
        out.append(item("readiness", FAIL, "readiness.json missing"))
    rl = rdir / "recorder.log"
    if rl.is_file():
        txt = rl.read_text(errors="replace")
        bad = [l for l in txt.splitlines() if re.search(r"\[(ERROR|FATAL)\]", l)]
        clean = "Recording stopped" in txt
        out.append(item("recorder_log", FAIL if bad or not clean else PASS,
                        f"{len(bad)} error line(s) (max 0); clean stop {clean}" + (f"; first: {bad[0][:120]}" if bad else "")))
    il = rdir / "external_imu.log"
    if il.is_file():
        steps = [float(x) for x in re.findall(r"max stamp step ([\d.]+) ms", il.read_text(errors="replace"))]
        errs = [l for l in il.read_text(errors="replace").splitlines() if re.search(r"\[(ERROR|FATAL)\]", l)]
        out.append(item("external_imu_log", FAIL if errs else above(max(steps) if steps else 0.0, EXT_IMU_STEP_MS),
                        f"max stamp step {max(steps) if steps else float('nan'):.2f} ms (warn {EXT_IMU_STEP_MS[0]}, fail {EXT_IMU_STEP_MS[1]}); {len(errs)} error line(s) (fail > 0)"))
    rs = rdir / "resources.jsonl"
    if rs.is_file():
        rows = [json.loads(l) for l in open(rs) if l.strip()]
        rows = [r for r in rows if not w0 or w0 / 1e9 <= r["epoch"] <= w1 / 1e9] or rows
        mem = [int(re.search(r"MemAvailable:\s+(\d+)", " ".join(r["memory"])).group(1)) for r in rows if "memory" in r]
        free = [r["free_bytes"] for r in rows if "free_bytes" in r]
        cpu = np.array([[int(v) for v in r["cpu"].split()[1:]] for r in rows if "cpu" in r])
        iow = float(np.diff(cpu[:, 4]).sum() / max(np.diff(cpu.sum(1)).sum(), 1)) if len(cpu) > 1 else 0.0
        bad = (mem and min(mem) < MEM_MIN_KB) or (free and min(free) < DISK_MIN_B) or iow > IOWAIT_MAX
        out.append(item("pi_resources", WARN if bad else PASS, f"min MemAvailable {min(mem)/1024 if mem else float('nan'):.0f} MB "
                        f"(min {MEM_MIN_KB/1024:.0f}); min free disk {min(free)/1e9 if free else float('nan'):.1f} GB (min "
                        f"{DISK_MIN_B/1e9:.0f}); I/O wait {iow:.1%} of CPU time (max {IOWAIT_MAX:.0%})"))
    return out


def run_level(per, rundir, expected=None):
    out = []
    present = [r for r, _, _ in per]
    if expected:
        miss = sorted(set(expected) - set(present))
        out.append(item("robots_present", FAIL if miss else PASS, f"{len(present)} of {len(expected)} manifest robots recorded"
                        + (f"; missing {', '.join(miss)}" if miss else "")))
    st = {r: s for r, _, s in per}
    # same software and camera clock settings on every robot
    for key in ("realsense_ros", "librealsense", "camera_fw", "lidar_driver"):
        vals = {r: s.get("versions", {}).get(key) for r, s in st.items()}
        distinct = sorted({str(v) for v in vals.values()})
        out.append(item(f"same_{key}", FAIL if len(distinct) > 1 or distinct == ["None"] else PASS,
                        ", ".join(f"{v}: {', '.join(r for r in vals if str(vals[r]) == v)}" for v in distinct)))
    scales = {r: s.get("versions", {}).get("odom_scales") for r, s in st.items()}
    out.append(item("odom_scales", PASS, "; ".join(f"{r} {v}" for r, v in scales.items()) + " (recorded for the paper; not judged)"))
    ccs = {}
    for r in present:
        f = rundir / "recording" / r / "camera_clock_settings.json"
        ccs[r] = f.read_text().strip() if f.is_file() else "missing"
    out.append(item("same_camera_clock_settings", WARN if len(set(ccs.values())) > 1 else PASS,
                    f"{len(set(ccs.values()))} distinct setting(s): " + "; ".join(sorted(set(ccs.values())))[:300]))
    tfs = {r: json.dumps({k: v for k, v in s.get("tf_static", {}).items() if "camera" not in k}, sort_keys=True)
           for r, s in st.items()}   # camera frames carry each camera's own factory extrinsics: expected to differ
    groups = {}
    for r, v in tfs.items():
        groups.setdefault(v, []).append(r)
    out.append(item("same_tf_static", WARN if len(groups) > 1 else PASS,
                    f"{len(groups)} distinct non-camera static-transform set(s)" + (": " + " | ".join(", ".join(g) for g in groups.values()) if len(groups) > 1 else "")))
    # robot clocks against the MoCap clock
    lat = {r: s["gt_receive_minus_stamp_ms"] for r, s in st.items() if "gt_receive_minus_stamp_ms" in s}
    if len(lat) > 1:
        spread = max(lat.values()) - min(lat.values())
        out.append(item("robot_clocks", above(spread, CLOCK_SPREAD_MS), f"median MoCap receive-minus-stamp per robot spread {spread:.1f} ms "
                        f"(warn {CLOCK_SPREAD_MS[0]:.0f}, fail {CLOCK_SPREAD_MS[1]:.0f}): " + ", ".join(f"{r} {v:+.1f}" for r, v in lat.items())))
    # robots too close (collision)
    tr = {r: s["_track"] for r, s in st.items() if "_track" in s}
    best = (math.inf, None, None, None)
    names = sorted(tr)
    for i, a in enumerate(names):
        for b in names[i + 1:]:
            A_, B_ = tr[a], tr[b]
            g = A_[(A_[:, 0] >= B_[0, 0]) & (A_[:, 0] <= B_[-1, 0]), 0]
            if not len(g):
                continue
            d = np.hypot(np.interp(g, A_[:, 0], A_[:, 1]) - np.interp(g, B_[:, 0], B_[:, 1]),
                         np.interp(g, A_[:, 0], A_[:, 2]) - np.interp(g, B_[:, 0], B_[:, 2]))
            k = int(np.argmin(d))
            if d[k] < best[0]:
                best = (float(d[k]), a, b, g[k])
    if best[1]:
        out.append(item("robot_separation", below(best[0], SEPARATION_M), f"closest approach {best[0]:.2f} m between {best[1]} and {best[2]} "
                        f"(MoCap pivots; warn < {SEPARATION_M[0]}, fail < {SEPARATION_M[1]} m)"))
    wins = {r: next((x for x in res if x["check"] == "record_phase" and x["level"] == PASS), None) for r, res, _ in per}
    ok = {r: w for r, w in wins.items() if w}
    if ok:
        s = max(w["start_ns"] for w in ok.values()); e = min(w["end_ns"] for w in ok.values())
        spread = (max(w["start_ns"] for w in ok.values()) - min(w["start_ns"] for w in ok.values())) / 1e9
        out.append(item("common_record_phase", PASS if e > s else FAIL,
                        f"{(e-s)/1e9:.1f} s shared by {len(ok)} robots; start spread {spread:.2f} s"))
    return out


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("run", type=Path); ap.add_argument("--out", type=Path)
    ap.add_argument("--robots", nargs="*"); ap.add_argument("--jobs", type=int, default=4)
    ap.add_argument("--manifest", type=Path, help="supervisor manifest (config.robots[].forward_yaw_offset_deg)")
    a = ap.parse_args(argv)
    rec = a.run / "recording"
    robots = a.robots or sorted(p.name for p in rec.iterdir() if p.is_dir() and re.fullmatch(r"agv\d+", p.name))
    out = a.out or a.run / "audit"; out.mkdir(parents=True, exist_ok=True)
    offsets = {}
    if a.manifest:
        offsets = {r["name"]: r["forward_yaw_offset_deg"] for r in json.loads(a.manifest.read_text())["config"]["robots"]}
    with ProcessPoolExecutor(a.jobs) as ex:
        per = list(ex.map(audit_robot, [(rec / r, r, offsets.get(r)) for r in robots]))
    run_items = run_level(per, a.run, list(offsets) or None)
    for _, _, st in per:
        st.pop("_track", None)
    verdict = worst(PASS, *(i["level"] for _, res, _ in per for i in res), *(i["level"] for i in run_items))
    report = {"run": str(a.run), "verdict": verdict, "run_checks": run_items,
              "robots": {r: {"verdict": worst(PASS, *(i["level"] for i in res)), "checks": res, "stats": st}
                         for r, res, st in per}}
    (out / "audit.json").write_text(json.dumps(report, indent=1, default=float) + "\n")
    md = [f"# Recording audit: {a.run.name}", "", f"**Verdict: {verdict}**", ""]
    md += [f"- {i['level']} {i['check']}: {i['message']}" for i in run_items] + [""]
    checks = []
    for _, res, _ in per:
        for i in res:
            if i["check"] not in checks:
                checks.append(i["check"])
    md += ["| check | " + " | ".join(robots) + " |", "|---|" + "---|" * len(robots)]
    lv = {r: {i["check"]: i["level"] for i in res} for r, res, _ in per}
    for c in checks:
        md.append(f"| {c} | " + " | ".join(lv[r].get(c, "") for r in robots) + " |")
    md += ["", "## Problems (FAIL, then WARN)", ""]
    for r, res, _ in per:
        bad = sorted((i for i in res if i["level"] != PASS), key=lambda i: -RANK[i["level"]])
        md.append(f"### {r}: {report['robots'][r]['verdict']}")
        md += [f"- {i['level']} {i['check']}: {i['message']}" for i in bad] or ["- none"]
        md.append("")
    (out / "AUDIT.md").write_text("\n".join(md) + "\n")
    print("\n".join(md))
    return 1 if verdict == FAIL else 0


if __name__ == "__main__":
    sys.exit(main())
