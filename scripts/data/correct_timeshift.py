"""Apply the registered Kalibr camera time shift to fleet_final inputs built before it was registered (12 Dec fix).

  PYTHONPATH=<code_final>/publication python correct_timeshift.py FLEET_FINAL_DIR [--dry-run]

For every <rec>/inputs/<robot>/inputs.json whose camera_clock time shift differs from the frozen registry
(pipeline.inputs.camera_time_shift, final-v1 robots.json), with the pipeline's own rule (inputs.apply_camera_time_shift
/ to_host: the shift is one constant added to every camera-derived host stamp):
  inputs/<robot>/apriltags.jsonl   host_stamp_ns = to_host(camera_stamp_ns, corrected clock)
  inputs/<robot>/clock.json, inputs.json camera_clock   corrected clock (+ camera_time_shift_corrected note)
  rtabmap_vo/<robot>/trajectory.tum   every stamp + delta (the VO reads pairs_host.txt, i.e. to_host stamps; poses
                                      depend only on frame differences, so they are unchanged)
Each changed file is written new (os.replace), so hard-linked copies elsewhere keep the original; the original is kept
next to it as <name>.ts0. Asserts every tag stamp moves by exactly delta. Prints one line per corrected robot.
"""
import json
import os
import sys
from pathlib import Path

from pipeline import inputs as I

root = Path(sys.argv[1]); dry = "--dry-run" in sys.argv
code = Path(I.__file__).resolve().parents[2]
registry = code / "publication" / "pipeline" / "robots.json"
calib = code / "calibration"
if not calib.is_dir():  # code checkouts from before the calibration folder moved to the top level
    calib = code / "agv2_ws" / "src" / "agv_bringup" / "calibration"
assert registry.is_file() and calib.is_dir(), (registry, calib)


def put(path, text):
    path = Path(path)
    keep = path.with_name(path.name + ".ts0")
    if not keep.exists():
        os.link(path, keep)
    tmp = path.with_name(path.name + ".tmp_ts")
    tmp.write_text(text)
    os.replace(tmp, path)


done = 0
for ij in sorted(root.glob("*/inputs/agv*/inputs.json")):
    rec, robot = ij.parents[2].name, ij.parent.name
    if rec.startswith("_") or rec.endswith("_360"):
        continue
    info = json.loads(ij.read_text())
    clock = info.get("camera_clock") or {}
    want = I.camera_time_shift(robot, registry=registry, calib_root=calib)
    if all(clock.get(k) == v for k, v in want.items()):
        continue
    delta = want["camera_time_shift_ns"] - int(clock.get("camera_time_shift_ns", 0) or 0)
    new_clock = {**clock, **want}
    d = ij.parent
    rows = [json.loads(l) for l in (d / "apriltags.jsonl").read_text().splitlines() if l.strip()]
    for row in rows:
        h = I.to_host(row["camera_stamp_ns"], new_clock)
        assert abs(h - row["host_stamp_ns"] - delta) <= 1000, (rec, robot, h, row["host_stamp_ns"], delta)   # to_host is float64 (~256 ns)
        row["host_stamp_ns"] = h
    vo = ij.parents[2] / "rtabmap_vo" / robot / "trajectory.tum"
    out = []
    for l in vo.read_text().splitlines():
        if not l.strip() or l.startswith("#"):
            out.append(l); continue
        s, rest = l.split(" ", 1)
        ns = int(s.split(".")[0]) * 10**9 + int(s.split(".")[1].ljust(9, "0")) + delta
        out.append(f"{ns // 10**9}.{ns % 10**9:09d} {rest}")
    note = {"from_ns": int(clock.get("camera_time_shift_ns", 0) or 0), "to_ns": want["camera_time_shift_ns"],
            "source": want["camera_time_shift_source"], "date": "2026-12-12",
            "rule": "pipeline.inputs.apply_camera_time_shift / to_host (constant added to camera-derived host stamps)"}
    print(f"{rec:10} {robot}: delta {delta / 1e6:+.3f} ms, {len(rows)} tag rows, "
          f"{sum(1 for l in out if l.strip() and not l.startswith('#'))} VO poses{' (dry run)' if dry else ''}")
    if dry:
        continue
    put(d / "apriltags.jsonl", "".join(json.dumps(r) + "\n" for r in rows))
    if (d / "clock.json").is_file():
        put(d / "clock.json", json.dumps(new_clock, indent=1) + "\n")
    put(vo, "\n".join(out) + "\n")
    tj = vo.with_name("trajectory.json")
    meta = json.loads(tj.read_text()); meta["camera_time_shift_corrected"] = note
    put(tj, json.dumps(meta, indent=1) + "\n")
    info["camera_clock"] = new_clock; info["camera_time_shift_corrected"] = note
    put(ij, json.dumps(info, indent=1) + "\n")
    done += 1
print(f"corrected {done} robot-recordings" + (" (dry run)" if dry else ""))
