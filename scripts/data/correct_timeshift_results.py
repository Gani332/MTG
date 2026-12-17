"""Apply the registered Kalibr camera time shift to a bag host's full results tree (12 Dec fix, second half).

  PYTHONPATH=<code_final>/publication python correct_timeshift_results.py RESULTS_DIR [RESULTS_DIR ...] [--dry-run]

correct_timeshift.py corrected the small fleet bundles (fleet_final). The bag hosts keep the full per-recording
results (<rec>/results/), which the per-robot re-score and the map builds read. For every
RESULTS_DIR/inputs/<robot>/inputs.json whose camera_clock time shift differs from the frozen registry, with the same
rule (pipeline.inputs.to_host; the shift is one constant added to every camera-derived host stamp):
  inputs/<robot>/rgbd/pairs_host.txt   rewritten by pipeline.inputs.write_host_pairs with the corrected clock (depth
                                       frames for the 3D maps are placed by these stamps); checked: every stamp + delta
  inputs/<robot>/apriltags.jsonl, clock.json, inputs.json camera_clock   as correct_timeshift.py
  rtabmap_vo/<robot>/trajectory.tum, orbslam3/<robot>/trajectory.tum    by test, independent of the inputs' clock:
                                       shifted only if every stamp sits on a frame's time WITHOUT the shift (a later
                                       method can have re-shifted the cached inputs after these ran, 10 Dec); both
                                       read pairs_host.txt and poses depend only on frame differences
ORB-SLAM3 + IMU and OpenVINS are not touched: they apply the full Kalibr shift themselves (remainder rule). Originals
are kept as <name>.ts0 (copies, since write_host_pairs writes in place). Prints one line per corrected robot.
"""
import json
import os
import shutil
import sys
from pathlib import Path

from pipeline import inputs as I

dry = "--dry-run" in sys.argv
roots = [Path(a) for a in sys.argv[1:] if a != "--dry-run"]
code = Path(I.__file__).resolve().parents[2]
registry = code / "publication" / "pipeline" / "robots.json"
calib = code / "calibration"
if not calib.is_dir():  # code checkouts from before the calibration folder moved to the top level
    calib = code / "agv2_ws" / "src" / "agv_bringup" / "calibration"
assert registry.is_file() and calib.is_dir(), (registry, calib)


def keep(path):
    k = path.with_name(path.name + ".ts0")
    if not k.exists():
        shutil.copy2(path, k)


def put(path, text):
    keep(path)
    tmp = path.with_name(path.name + ".tmp_ts")
    tmp.write_text(text)
    os.replace(tmp, path)


def stamps(path):
    return [I.parse_stamp_ns(l.split()[0]) for l in path.read_text().splitlines() if l.strip() and not l.startswith("#")]


def shifted_tum(path, delta):
    out = []
    for l in path.read_text().splitlines():
        if not l.strip() or l.startswith("#"):
            out.append(l); continue
        s, rest = l.split(" ", 1)
        ns = int(s.split(".")[0]) * 10**9 + int(s.split(".")[1].ljust(9, "0")) + delta
        out.append(f"{ns // 10**9}.{ns % 10**9:09d} {rest}")
    return out


def on_frames(ts, frames):
    """How many of the trajectory stamps sit on a frame stamp (within 1 us; to_host is float64)."""
    import bisect
    ref, c = sorted(frames), 0
    for t in ts:
        i = bisect.bisect_left(ref, t - 1000); c += i < len(ref) and abs(ref[i] - t) <= 1000
    return c


done = 0
for root in roots:
    for ij in sorted(root.glob("inputs/agv*/inputs.json")):
        robot, d = ij.parent.name, ij.parent
        info = json.loads(ij.read_text())
        clock = info.get("camera_clock") or {}
        want = I.camera_time_shift(robot, registry=registry, calib_root=calib)
        new_clock = {**clock, **want}
        note = {"to_ns": want["camera_time_shift_ns"], "source": want["camera_time_shift_source"], "date": "2026-12-12",
                "rule": "pipeline.inputs.apply_camera_time_shift / to_host (constant added to camera-derived host stamps)"}
        ph = d / "rgbd" / "pairs_host.txt"
        acts = []
        # 1. inputs (pairs_host, tags, clock) if their clock is not the registry's
        if not all(clock.get(k) == v for k, v in want.items()):
            delta = want["camera_time_shift_ns"] - int(clock.get("camera_time_shift_ns", 0) or 0)
            rows = [json.loads(l) for l in (d / "apriltags.jsonl").read_text().splitlines() if l.strip()]
            for row in rows:
                h = I.to_host(row["camera_stamp_ns"], new_clock)
                assert abs(h - row["host_stamp_ns"] - delta) <= 1000, (root, robot, h, row["host_stamp_ns"], delta)
                row["host_stamp_ns"] = h
            acts.append(f"inputs {delta / 1e6:+.3f} ms")
            if not dry:
                if ph.is_file():
                    old = stamps(ph); keep(ph)
                    I.write_host_pairs(d / "rgbd", new_clock)
                    new = stamps(ph)
                    assert len(old) == len(new) and all(abs(b - a - delta) <= 1000 for a, b in zip(old, new)), (root, robot)
                put(d / "apriltags.jsonl", "".join(json.dumps(r) + "\n" for r in rows))
                if (d / "clock.json").is_file():
                    put(d / "clock.json", json.dumps(new_clock, indent=1) + "\n")
                info["camera_clock"] = new_clock; info["camera_time_shift_corrected"] = {**note, "from_ns": int(clock.get("camera_time_shift_ns", 0) or 0)}
                put(ij, json.dumps(info, indent=1) + "\n")
        # 2. camera trajectories, by test: shifted only if their stamps sit on the frames' times without the shift
        if want["camera_time_shift_ns"] and ph.is_file():
            frames_now = stamps(ph) if not dry or not acts else [t + 0 for t in stamps(ph)]
            if dry and acts:   # dry run: inputs not yet rewritten; derive the corrected frame times
                frames_now = [I.to_host(int(Path(l.split()[1]).stem), new_clock)
                              for l in ph.read_text().splitlines() if l.strip()]
            frames_old = [t - want["camera_time_shift_ns"] for t in frames_now]
            for m in ("rtabmap_vo", "orbslam3"):
                p = root / m / robot / "trajectory.tum"
                if not p.is_file():
                    continue
                ts = stamps(p)
                a, b = on_frames(ts, frames_now), on_frames(ts, frames_old)
                if a == len(ts):
                    continue
                assert b == len(ts) and a == 0, (root, robot, m, len(ts), a, b)
                acts.append(f"{m} {len(ts)} poses {want['camera_time_shift_ns'] / 1e6:+.3f} ms")
                if not dry:
                    put(p, "\n".join(shifted_tum(p, want["camera_time_shift_ns"])) + "\n")
                    tj = p.with_name("trajectory.json")
                    if tj.is_file():
                        meta = json.loads(tj.read_text()); meta["camera_time_shift_corrected"] = {**note, "from_ns": 0}
                        put(tj, json.dumps(meta, indent=1) + "\n")
                    assert on_frames(stamps(p), frames_now) == len(ts), (root, robot, m, "not on frames after shift")
        if acts:
            done += 1
            print(f"{root.parent.name:10} {robot}: " + "; ".join(acts) + (" (dry run)" if dry else ""))
print(f"corrected {done} robot-recordings" + (" (dry run)" if dry else ""))
