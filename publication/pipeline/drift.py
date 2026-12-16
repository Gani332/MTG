#!/usr/bin/env python3
"""drift.py: KITTI-style relative drift of a trajectory against MoCap, per distance travelled.

  python3 -m pipeline.drift <traj_dir> <truth_dir> <registry.json> [--out <dir>] [--lengths-m 0.5 1 2 4]

Complements pipeline.evaluate (ATE over the whole path, which accumulates drift, and 1 s RPE, which at our speeds is
a few centimetres of motion): for every segment that starts on a 1 s grid and ends where the MoCap path has
travelled L metres, compare the estimated relative motion with MoCap's (KITTI odometry protocol, Geiger et al. 2012,
with room-scale lengths instead of 100-800 m):
    E = inv(gt_i^-1 gt_j) (est_i^-1 est_j)      (planar SE(2))
    translational drift = |E.t| / L   (reported in %),   rotational drift = |E.theta| / L   (deg/m)
Same inputs and frames as pipeline.evaluate: truth moved to the estimated sensor's point by its lever arm, the
estimate planarised, the 10 Hz grid in the evaluation window, the 250 ms association tolerance, MoCap outages
excluded, and no segment bridges a gap in either track. No alignment is needed (relative motion only), so the
metric is the same for per-robot and shared-map methods. Segments are not wrapped: a segment that would run past a
gap or the end of the window is dropped.
Writes drift.json in --out (default <traj_dir>/eval). pipeline.evaluate and its result.json are not touched.
"""
import argparse
import json
import math
from pathlib import Path

import numpy as np

from pipeline import evaluate as ev, tum

GRID_NS = 100_000_000          # 10 Hz, as the frozen scorer
START_EVERY = 10               # segment starts every 1 s of grid
LENGTHS_M = (0.5, 1.0, 2.0, 4.0)


def wrap(a):
    return (a + np.pi) % (2 * np.pi) - np.pi


def rel(xy, yaw, i, j):
    """Motion from pose i to pose j in pose i's frame: (dx, dy, dtheta)."""
    c, s = np.cos(yaw[i]), np.sin(yaw[i])
    d = xy[j] - xy[i]
    return np.array([c * d[0] + s * d[1], -s * d[0] + c * d[1], wrap(yaw[j] - yaw[i])])


def segment_errors(gxy, gyaw, exy, eyaw, valid, lengths=LENGTHS_M, start_every=START_EVERY):
    """Grid-aligned truth/estimate arrays (same length) and a validity mask -> {L: [(t_err, r_err_rad)]}."""
    out = {L: [] for L in lengths}
    n = len(valid)
    # contiguous valid runs only: no segment crosses a gap
    k = 0
    while k < n:
        if not valid[k]:
            k += 1
            continue
        e = k
        while e + 1 < n and valid[e + 1]:
            e += 1
        if e > k:
            dist = np.concatenate([[0.0], np.cumsum(np.linalg.norm(np.diff(gxy[k:e + 1], axis=0), axis=1))])
            for i in range(0, e - k + 1, start_every):
                for L in lengths:
                    j = int(np.searchsorted(dist, dist[i] + L))
                    if j > e - k:
                        break
                    g = rel(gxy[k:], gyaw[k:], i, j)
                    m = rel(exy[k:], eyaw[k:], i, j)
                    # E = inv(G) M, both SE(2)
                    c, s = math.cos(g[2]), math.sin(g[2])
                    dx, dy = m[0] - g[0], m[1] - g[1]
                    et = np.array([c * dx + s * dy, -s * dx + c * dy])
                    out[L].append((float(np.linalg.norm(et)) / L, abs(float(wrap(m[2] - g[2]))) / L))
        k = e + 1
    return out


def summarise(errs):
    per = {}
    allt, allr = [], []
    for L, v in errs.items():
        if v:
            t = np.array([a for a, _ in v]); r = np.array([b for _, b in v])
            per[f"{L:g}m"] = {"segments": len(v), "trans_pct": float(100 * t.mean()),
                              "rot_deg_per_m": float(np.degrees(r.mean()))}
            allt += list(t); allr += list(r)
        else:
            per[f"{L:g}m"] = {"segments": 0, "trans_pct": None, "rot_deg_per_m": None}
    return {"mean_over_lengths": {"segments": len(allt),
                                  "trans_pct": float(100 * np.mean(allt)) if allt else None,
                                  "rot_deg_per_m": float(np.degrees(np.mean(allr))) if allr else None},
            "per_length": per}


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("traj", type=Path); ap.add_argument("truth", type=Path); ap.add_argument("registry", type=Path)
    ap.add_argument("--out", type=Path)
    ap.add_argument("--lengths-m", type=float, nargs="+", default=list(LENGTHS_M))
    ap.add_argument("--tolerance-ms", type=float, default=250)
    a = ap.parse_args(argv)
    out = a.out or a.traj / "eval"; out.mkdir(parents=True, exist_ok=True)

    t, P, Q, meta = tum.read(a.traj)
    robot, frame = meta["robot"], meta["frame"]
    reg = json.loads(a.registry.read_text())
    dx, dy = reg["robots"][robot]["lever_arm_from_pivot_m"][frame]
    tg, gxy, gyaw = ev.load_truth(a.truth, robot)
    c, s = np.cos(gyaw), np.sin(gyaw)
    gxy = gxy + np.stack([c * dx - s * dy, s * dx + c * dy], 1)
    exy, eyaw, _ = ev.planarise(t, P, Q, meta)
    t0, t1 = ev.window(a.truth)
    grid = np.arange(t0, t1, GRID_NS, dtype=np.int64)
    tol = int(a.tolerance_ms * 1e6)
    gi, gok = ev.associate(grid, tg, tol)
    ei, eok = ev.associate(grid, t, tol)
    valid = gok & eok
    for lo, hi in ev.outages(a.truth, robot):
        valid &= ~((grid >= lo) & (grid < hi))
    errs = segment_errors(gxy[gi], gyaw[gi], exy[ei], eyaw[ei], valid, tuple(a.lengths_m))
    result = {"robot": robot, "algorithm": meta["algorithm"], "frame": frame,
              "metric": "KITTI-style relative drift per distance travelled (planar SE(2), no alignment)",
              "tolerance_ms": a.tolerance_ms, "start_every_s": START_EVERY * GRID_NS / 1e9,
              "scale_free_estimator": not meta["metric"], **summarise(errs)}
    (out / "drift.json").write_text(json.dumps(result, indent=1) + "\n")
    m = result["mean_over_lengths"]
    print(f"{robot} {meta['algorithm']}: drift {m['trans_pct'] if m['trans_pct'] is not None else float('nan'):.2f} % "
          f"/ {m['rot_deg_per_m'] if m['rot_deg_per_m'] is not None else float('nan'):.2f} deg/m "
          f"over {m['segments']} segments")


if __name__ == "__main__":
    main()
