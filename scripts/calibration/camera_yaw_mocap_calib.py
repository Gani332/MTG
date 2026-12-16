#!/usr/bin/env python3
"""Camera (visual-odometry) heading in the robot frame, per robot, from MoCap-referenced hand-eye calibration pooled
over the recordings of one MoCap session.

    python3 scripts/calibration/camera_yaw_mocap_calib.py [--registry robots.json] [--front-end rtabmap_vo] OUT.json \
        LABEL=RESULTS_DIR [LABEL=RESULTS_DIR ...]

RESULTS_DIR holds truth/ (truth_floor.csv, evaluation window, outages) and the front end's trajectories in
<front_end>/<robot>/ or methods/<front_end>/<robot>/ (trajectory.tum + trajectory.json, as pipeline.run writes them).
LABEL names the recording as in the lidar calibration (e.g. S1/2026-12-07_8robots_run1).

Why: the fleet back ends (GBP, ADMM, MESA) express lidar scan matches in the front end's planar frame. With the
camera-frame visual odometry as front end, that frame's forward direction is the camera's optical axis projected on
the floor, which on a hand-mounted D455 can sit a few degrees off the robot's forward direction. The lidar heading
those factors need is therefore (lidar heading in the robot frame) - (camera heading in the robot frame). Both are
measured against the same MoCap forward direction, so any error in the MoCap rigid-body heading cancels in the
difference.

Method (planar hand-eye on translations, the same closed form as the lidar calibration):
  * front-end poses planarised exactly as the fleet back ends do (pipeline.evaluate.planarise: plane, forward axis);
  * MoCap pivot poses moved to the camera point with the registry lever arm (camera), outside outages and inside the
    evaluation window;
  * pairs 6 s apart every 1 s (2 and 4 s give pooled values within ~1 deg but less stable leave-one-out
    values; the scatter is not VO jitter, so a longer baseline costs nothing); kept only when the robot moved >= 0.10 m (translation carries the heading) and the
    front end agrees with MoCap on the pair's rotation within 3 deg and on its length within 5 cm + 10 % (drops
    tracking failures and resets; reported);
  * the heading delta (front-end frame relative to the MoCap forward frame) is the rotation that best maps front-end
    displacements onto MoCap displacements (2D Procrustes, no scale);
  * all recordings of a robot in the session are pooled; each run is refitted leave-this-run-out so a run never uses
    its own MoCap.
Only a fixed mounting constant is calibrated; no SLAM method sees MoCap.
Output schema matches the lidar calibration files (heading_deg/heading_rad, runs.<label>.leave_this_run_out_heading_deg,
recording_windows_epoch_s; "mirror" is always false) so pipeline.lidar_cal session/leave-out rules apply unchanged.
"""
import json
import math
import sys
from concurrent.futures import ProcessPoolExecutor
from pathlib import Path

import numpy as np

PUB = Path(__file__).resolve().parents[2] / "publication"
sys.path.insert(0, str(PUB))
from pipeline import evaluate as E, tum   # noqa: E402


def _opt(name, default):
    return sys.argv[sys.argv.index(name) + 1] if name in sys.argv else default


REG_PATH = Path(_opt("--registry", PUB / "pipeline/robots.json"))
REG = json.loads(REG_PATH.read_text())
FRONT_END = _opt("--front-end", "rtabmap_vo")
PAIR_DT_S, PAIR_EVERY_S, MIN_MOVE_M = float(_opt("--pair-dt", 6.0)), 1.0, 0.10
MAX_ROT_DIFF_DEG, MAX_LEN_DIFF_M, MAX_LEN_DIFF_FRAC = 3.0, 0.05, 0.10
MAX_GAP_NS = 100_000_000


def rot(a):
    c, s = math.cos(a), math.sin(a)
    return np.array([[c, -s], [s, c]])


def wrap(a):
    return (a + math.pi) % (2 * math.pi) - math.pi


def interp(t, T, P):
    i = int(np.clip(np.searchsorted(T, t), 1, len(T) - 1))
    if t < T[0] or t > T[-1] or T[i] - T[i - 1] > MAX_GAP_NS:
        return None
    w = (t - T[i - 1]) / (T[i] - T[i - 1])
    return P[i - 1] + w * (P[i] - P[i - 1])


def relative(a, b):
    return np.array([*(rot(a[2]).T @ (b[:2] - a[:2])), wrap(b[2] - a[2])])


def traj_dir(results, robot):
    for d in (results / FRONT_END / robot, results / "methods" / FRONT_END / robot):
        if (d / "trajectory.tum").is_file():
            return d
    return None


def pairs(results, robot):
    """[(front-end motion A, MoCap motion B)] at the camera point, plus counts, for one robot in one run."""
    d = traj_dir(results, robot)
    if d is None:
        return [], {"reason": f"no {FRONT_END} trajectory"}
    t, P, Q, meta = tum.read(d)
    xy, yaw, _ = E.planarise(t, P, Q, meta)
    arms = REG["robots"][robot]["lever_arm_from_pivot_m"]
    if meta["frame"] not in arms:
        return [], {"reason": f"no lever arm for frame {meta['frame']}"}
    fe = np.column_stack([xy, np.unwrap(yaw)])
    tg, gxy, gyaw = E.load_truth(results / "truth", robot)
    dx, dy = arms[meta["frame"]]
    c, s = np.cos(gyaw), np.sin(gyaw)
    G = np.column_stack([gxy[:, 0] + c * dx - s * dy, gxy[:, 1] + s * dx + c * dy, np.unwrap(gyaw)])
    keep = np.ones(len(tg), bool)
    for lo, hi in E.outages(results / "truth", robot):
        keep &= ~((tg >= lo) & (tg < hi))
    w0, w1 = E.window(results / "truth")
    keep &= (tg >= w0) & (tg <= w1)
    tg, G = tg[keep], G[keep]
    out, n = [], {"candidates": 0, "too_little_motion": 0, "front_end_disagrees": 0}
    for tc in np.arange(max(t[0], tg[0]), min(t[-1], tg[-1]) - PAIR_DT_S * 1e9, PAIR_EVERY_S * 1e9):
        t1 = tc + PAIR_DT_S * 1e9
        a0, a1, b0, b1 = interp(tc, t, fe), interp(t1, t, fe), interp(tc, tg, G), interp(t1, tg, G)
        if a0 is None or a1 is None or b0 is None or b1 is None:
            continue
        n["candidates"] += 1
        A, B = relative(a0, a1), relative(b0, b1)
        lb = math.hypot(*B[:2])
        if lb < MIN_MOVE_M:
            n["too_little_motion"] += 1; continue
        if (abs(math.degrees(wrap(A[2] - B[2]))) > MAX_ROT_DIFF_DEG or
                abs(math.hypot(*A[:2]) - lb) > MAX_LEN_DIFF_M + MAX_LEN_DIFF_FRAC * lb):
            n["front_end_disagrees"] += 1; continue
        out.append((A, B))
    return out, n


def fit(recs):
    if len(recs) < 10:
        return None
    U = np.array([a[:2] for a, _ in recs]); V = np.array([b[:2] for _, b in recs])
    H = U.T @ V
    d = math.atan2(H[0, 1] - H[1, 0], H[0, 0] + H[1, 1])
    res = V - U @ rot(d).T
    ang = np.degrees([wrap(math.atan2(v[1], v[0]) - math.atan2(u[1], u[0]) - d) for u, v in zip(U, V)])
    return {"heading_deg": round(math.degrees(d), 2), "heading_rad": d, "pairs": len(recs),
            "trans_rms_mm": round(1000 * float(np.sqrt(np.mean(np.sum(res ** 2, 1)))), 1),
            "pair_angle_residual_sd_deg": round(float(np.std(ang)), 2)}


def robot_calibration(args):
    robot, runs = args
    per, counts = {}, {}
    for label, d in runs.items():
        p, n = pairs(d, robot)
        counts[label] = n
        if p:
            per[label] = p
    if not per:
        return robot, {"status": "failed", "reason": "no usable pairs", "pair_counts": counts}
    best = fit([r for p in per.values() for r in p])
    if best is None:
        return robot, {"status": "failed", "reason": "fewer than 10 usable pairs over all runs", "pair_counts": counts}
    runs_out = {}
    for label, p in per.items():
        own = fit(p)
        loo = fit([r for k, q in per.items() if k != label for r in q]) if len(per) > 1 else None
        runs_out[label] = {"own_run_heading_deg": own and own["heading_deg"], "own_run_pairs": own and own["pairs"],
                           "leave_this_run_out_heading_deg": loo and loo["heading_deg"], "pair_counts": counts[label]}
    loo_dev = [abs(v["leave_this_run_out_heading_deg"] - best["heading_deg"])
               for v in runs_out.values() if v["leave_this_run_out_heading_deg"] is not None]
    return robot, {"status": "ok", "mirror": False, **best,
                   "max_leave_one_run_out_change_deg": round(max(loo_dev), 2) if loo_dev else None, "runs": runs_out}


def main():
    args = list(sys.argv[1:])
    for flag in ("--registry", "--front-end", "--pair-dt"):
        if flag in args:
            i = args.index(flag); del args[i:i + 2]
    out = Path(args[0])
    runs = {}
    for a in args[1:]:
        label, _, d = a.partition("=")
        runs[label] = Path(d).expanduser()
    found = sorted({p.name for d in runs.values() for base in (d / FRONT_END, d / "methods" / FRONT_END)
                    if base.is_dir() for p in base.iterdir() if (p / "trajectory.tum").is_file()})
    robots = [r for r in found if r in REG["robots"]]
    with ProcessPoolExecutor() as ex:
        res = dict(ex.map(robot_calibration, [(r, runs) for r in robots]))
    res.update({r: {"status": "failed", "reason": f"not in {REG_PATH.name} (no MoCap lever arm)"}
                for r in found if r not in REG["robots"]})
    doc = {"what": f"heading of the {FRONT_END} front end's planar frame in the robot frame (deg, + = to the left of "
                   "the MoCap forward direction), one fixed value per robot per MoCap session",
           "use": "lidar heading in the front-end frame = lidar heading (calibration/lidar) - this heading",
           "method": __doc__.split("Method")[1].split("Only a fixed")[0].strip(),
           "front_end": FRONT_END, "registry": REG_PATH.name,
           "pair_dt_s": PAIR_DT_S, "pair_every_s": PAIR_EVERY_S, "min_move_m": MIN_MOVE_M,
           "gates": {"max_rot_diff_deg": MAX_ROT_DIFF_DEG, "max_len_diff_m": MAX_LEN_DIFF_M,
                     "max_len_diff_frac": MAX_LEN_DIFF_FRAC},
           "recordings": sorted(runs),
           "recording_windows_epoch_s": {k: [w / 1e9 for w in E.window(d / "truth")] for k, d in sorted(runs.items())},
           "results_dirs": {k: str(d).replace(str(Path.home()), "~") for k, d in sorted(runs.items())},
           "robots": res}
    out.write_text(json.dumps(doc, indent=1) + "\n")
    for r, v in res.items():
        if v["status"] == "ok":
            per_run = ", ".join(f"{k.split('/')[-1]} {x['own_run_heading_deg']}" for k, x in v["runs"].items())
            print(f"{r}: {v['heading_deg']:+6.2f} deg  pairs {v['pairs']:4d}  sd {v['pair_angle_residual_sd_deg']:.2f}  "
                  f"LOO max change {v['max_leave_one_run_out_change_deg']}  | per run: {per_run}")
        else:
            print(f"{r}: {v.get('reason')}")


if __name__ == "__main__":
    main()
