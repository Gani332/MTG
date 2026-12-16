#!/usr/bin/env python3
"""make_real_truth.py <s1_extract_dir> <out_dir> [--gap-s 0.25] [--fleet-min 4]: MoCap reference for scoring the real
S1 pilot, written in the scorers' CSV schema (clock_s, scenario_s, slot, x_m, y_m, yaw_rad).

Exploratory, provisional. Outputs, all from GT only (no estimator output is used anywhere):
  truth_raw.csv      MoCap x, y as recorded; yaw = quaternion yaw about MoCap z + the run's forward_yaw_offset_deg
  truth_floor.csv    the same samples in a floor plane fitted to every robot's GT position (PCA normal). The S1 MoCap
                     frame is tilted ~36 deg from the floor, so raw x/y is not a metric floor frame. PROVISIONAL until
                     the lab floor/axes check; keep truth_raw.csv beside it
  floor_plane.json   centroid, normal, rotation, per-robot height and residual statistics
  gt_outages.json    per-robot GT gaps > gap_s, and fleet outage windows where >= fleet_min robots are in a gap at once
Header stamps are used as recorded. Their spacing is bursty (they behave like arrival times); scorers must report
sensitivity to the interpolation limit and to a GT latency shift rather than assume they are capture times.
"""
import argparse
import csv
import json
import math
from pathlib import Path

import numpy as np


def body_x(q):
    x, y, z, w = q.T
    return np.stack([1 - 2 * (y * y + z * z), 2 * (x * y + w * z), 2 * (x * z - w * y)], 1)


def write(path, rows):
    with open(path, "w", newline="") as f:
        w = csv.writer(f); w.writerow(["clock_s", "scenario_s", "slot", "x_m", "y_m", "yaw_rad"]); w.writerows(rows)


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("extract", type=Path); ap.add_argument("out", type=Path)
    ap.add_argument("--gap-s", type=float, default=0.25); ap.add_argument("--fleet-min", type=int, default=4)
    a = ap.parse_args(); a.out.mkdir(parents=True, exist_ok=True)
    man = json.loads((a.extract / "supervisor_manifest.json").read_text())
    cfg = {r["name"]: r for r in man["config"]["robots"]}
    win = json.loads(next(a.extract.glob("*_timing_recheck.json")).read_text())["evaluation_window"]
    t0, t1 = win["start_epoch"], win["end_epoch"]
    G = {}
    for r in sorted(cfg):
        g = np.load(a.extract / f"{r}.npz")["gt"]; t = g[:, 0] / 1e9
        G[r] = g[(t >= t0) & (t <= t1)]
    P = np.vstack([g[:, 2:5] for g in G.values()])
    c = P.mean(0); _, vec = np.linalg.eigh(np.cov((P - c).T)); n = vec[:, 0] * np.sign(vec[2, 0])
    e1 = np.array([1.0, 0, 0]) - n[0] * n; e1 /= np.linalg.norm(e1); R = np.vstack([e1, np.cross(n, e1), n])
    res = np.einsum("ij,j->i", P - c, n)
    raw, flo, gaps = [], [], {}
    for r, g in G.items():
        ns = g[:, 0].astype(np.int64); q = g[:, 5:9]; off = math.radians(cfg[r]["forward_yaw_offset_deg"])
        bx = body_x(q); yaw_raw = np.arctan2(bx[:, 1], bx[:, 0]) + off
        p = np.einsum("ij,kj->ik", g[:, 2:5] - c, R)
        bp = np.einsum("ij,kj->ik", bx, R)
        yaw_f = np.arctan2(bp[:, 1], bp[:, 0]) + off
        for i in range(len(ns)):
            st = f"{ns[i] // 10**9}.{ns[i] % 10**9:09d}"; sc = f"{ns[i] / 1e9 - t0:.6f}"
            raw.append([st, sc, r, f"{g[i, 2]:.6f}", f"{g[i, 3]:.6f}", f"{math.remainder(yaw_raw[i], 2 * math.pi):.6f}"])
            flo.append([st, sc, r, f"{p[i, 0]:.6f}", f"{p[i, 1]:.6f}", f"{math.remainder(yaw_f[i], 2 * math.pi):.6f}"])
        d = np.diff(ns) / 1e9; k = np.where(d > a.gap_s)[0]
        gaps[r] = [[float(ns[i] / 1e9), float(ns[i + 1] / 1e9)] for i in k]
    # fleet windows: sweep the union of per-robot gaps and keep spans covered by >= fleet_min robots
    ev = sorted([(s, 1) for v in gaps.values() for s, _ in v] + [(e, -1) for v in gaps.values() for _, e in v])
    fleet, depth, start = [], 0, None
    for t, dlt in ev:
        before = depth; depth += dlt
        if before < a.fleet_min <= depth: start = t
        elif before >= a.fleet_min > depth and start is not None: fleet.append([start, t]); start = None
    write(a.out / "truth_raw.csv", raw); write(a.out / "truth_floor.csv", flo)
    (a.out / "floor_plane.json").write_text(json.dumps(
        {"status": "provisional: fitted from GT, pending the lab floor/axes check",
         "evaluation_window_epoch_s": [t0, t1], "centroid": c.tolist(), "normal": n.tolist(),
         "tilt_from_mocap_z_deg": math.degrees(math.acos(abs(n[2]))), "R_floor_from_mocap": R.tolist(),
         "residual_std_m": float(res.std()), "residual_max_m": float(abs(res).max()),
         "per_robot_height_m": {r: [float(np.einsum("ij,j->i", g[:, 2:5] - c, n).mean()),
                                    float(np.einsum("ij,j->i", g[:, 2:5] - c, n).std())]
                                for r, g in G.items()}}, indent=1) + "\n")
    (a.out / "gt_outages.json").write_text(json.dumps(
        {"gap_s": a.gap_s, "fleet_min_robots": a.fleet_min, "fleet_windows_epoch_s": fleet,
         "per_robot_gaps_epoch_s": gaps}, indent=1) + "\n")
    print(f"floor tilt {math.degrees(math.acos(abs(n[2]))):.1f} deg, residual {res.std() * 1000:.1f} mm; "
          f"{len(fleet)} fleet outage windows; per-robot gaps > {a.gap_s} s: " + ", ".join(f"{r} {len(v)}" for r, v in gaps.items()))


if __name__ == "__main__":
    main()
