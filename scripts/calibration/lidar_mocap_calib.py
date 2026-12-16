#!/usr/bin/env python3
"""Lidar heading in the base frame, per robot, from MoCap-referenced hand-eye calibration pooled over recordings.

    python3 scripts/calibration/lidar_mocap_calib.py [--registry robots.json] OUT.json RESULTS_DIR [RESULTS_DIR ...]

RESULTS_DIR is a run's results folder in the archive layout (<scenario>/<run>/results) holding
gbp_inputs/inputs/<robot>/{scans.npz, odom_reint.tum} and truth/ (truth_floor.csv, evaluation window, outages).

Method (same scan-pair hand-eye as pipeline.lidar.LidarRobot.calibrate, with two changes):
  * The reference motion is MoCap (pivot moved to the base point with the registry lever arm), not wheel odometry,
    so odometry bias cannot enter the calibration. MoCap is used only to calibrate a fixed mounting constant; no
    SLAM method sees it.
  * Pairs are 2 s apart (every 1 s) instead of 0.5 s: at the robots' speed a 0.5 s pair moves ~4 cm against ~2 cm
    of scan-matching error, which made per-run headings spread 9-11 deg. At 2 s (~17 cm) the spread is 3-5 deg.
  * All recordings of a robot are pooled into one fit (the lidar is fixed, so the heading is one number). Each run is
    also refitted leave-one-run-out to show the pooled value does not depend on any single recording.
Beam order (mirror) is chosen per robot as in pipeline.lidar. Translation stays at the CAD mount position.
"""
import json
import math
import sys
from concurrent.futures import ProcessPoolExecutor
from pathlib import Path

import numpy as np

PUB = Path(__file__).resolve().parents[2] / "publication"
sys.path.insert(0, str(PUB))
from pipeline import evaluate as E, lidar as LID   # noqa: E402

REG_PATH = Path(sys.argv[sys.argv.index("--registry") + 1]) if "--registry" in sys.argv else PUB / "pipeline/robots.json"
REG = json.loads(REG_PATH.read_text())   # module level, so worker processes see the same registry
MOUNT = np.array(REG["cad_base_to_sensor"]["laser"]["xyz"][:2])
CFG = LID.DEFAULTS
PAIR_DT_S, PAIR_EVERY_S, MAX_SCAN_DT_NS, MAX_MOCAP_GAP_NS = 2.0, 1.0, 75_000_000, 50_000_000


def mocap_base(truth, robot):
    tg, gxy, gyaw = E.load_truth(truth, robot)
    dx, dy = REG["robots"][robot]["lever_arm_from_pivot_m"]["base"]
    c, s = np.cos(gyaw), np.sin(gyaw)
    P = np.column_stack([gxy[:, 0] + c * dx - s * dy, gxy[:, 1] + s * dx + c * dy, np.unwrap(gyaw)])
    keep = np.ones(len(tg), bool)
    for lo, hi in E.outages(truth, robot):
        keep &= ~((tg >= lo) & (tg < hi))
    w0, w1 = E.window(truth)
    keep &= (tg >= w0) & (tg <= w1)
    return tg[keep], P[keep]


def pose_at(t, T, P):
    i = int(np.clip(np.searchsorted(T, t), 1, len(T) - 1))
    if t < T[0] or t > T[-1] or T[i] - T[i - 1] > MAX_MOCAP_GAP_NS:
        return None
    w = (t - T[i - 1]) / (T[i] - T[i - 1])
    return P[i - 1] + w * (P[i] - P[i - 1])


def pairs(results, robot):
    """[(MoCap base motion A, {mirror: lidar ICP motion B or None})] for one robot in one run."""
    inp = results / "gbp_inputs/inputs" / robot
    if not (inp / "scans.npz").is_file():
        return []
    sc = dict(np.load(inp / "scans.npz"))
    T, P = mocap_base(results / "truth", robot)
    st = sc["t_ns"]; out = []
    for tc in np.arange(st[0], st[-1] - PAIR_DT_S * 1e9, PAIR_EVERY_S * 1e9):
        i = int(np.argmin(np.abs(st - tc))); j = int(np.argmin(np.abs(st - (tc + PAIR_DT_S * 1e9))))
        if abs(st[i] - tc) > MAX_SCAN_DT_NS or abs(st[j] - tc - PAIR_DT_S * 1e9) > MAX_SCAN_DT_NS:
            continue
        a, b = pose_at(st[i], T, P), pose_at(st[j], T, P)
        if a is None or b is None:
            continue
        A = LID.relative(a, b)
        if math.hypot(*A[:2]) < 0.03 and abs(A[2]) < math.radians(3):
            continue
        B = {}
        for mirror in (False, True):
            pi = LID.points(sc, i, CFG["max_range_m"], mirror, CFG["self_radius_m"])
            pj = LID.points(sc, j, CFG["max_range_m"], mirror, CFG["self_radius_m"])
            B[mirror] = None
            if len(pi) >= 40 and len(pj) >= 40:
                Bm, frac, _ = LID.icp(pj, pi, [0, 0, A[2]])
                if frac >= 0.7:
                    B[mirror] = Bm
        out.append((A, B))
    return out


def fit(recs, mirror):
    U, V, ra, rb = [], [], [], []
    for A, B in recs:
        if B[mirror] is None:
            continue
        U.append(B[mirror][:2]); V.append(A[:2] + (LID.rot(A[2]) - np.eye(2)) @ MOUNT)
        ra.append(A[2]); rb.append(B[mirror][2])
    if len(U) < 10:
        return None
    keep, _, _ = LID.calibration_rotation_inliers(np.array(ra), np.array(rb), CFG)
    U, V = np.array(U)[keep], np.array(V)[keep]
    H = U.T @ V
    phi = math.atan2(H[0, 1] - H[1, 0], H[0, 0] + H[1, 1])
    res = V - U @ LID.rot(phi).T
    rr = np.arctan2(np.sin(np.array(rb)[keep] - np.array(ra)[keep]), np.cos(np.array(rb)[keep] - np.array(ra)[keep]))
    return {"heading_deg": round(math.degrees(phi) % 360, 2), "heading_rad": phi % (2 * math.pi), "pairs": int(keep.sum()),
            "trans_rms_mm": round(1000 * float(np.sqrt(np.mean(np.sum(res ** 2, 1)))), 1),
            "_score": float(np.sqrt(np.mean(rr ** 2))) + float(np.sqrt(np.mean(np.sum(res ** 2, 1))))}


def robot_calibration(args):
    robot, runs = args
    per = {label: p for label, d in runs.items() if (p := pairs(d, robot))}
    if not per:
        return robot, None
    pooled = [r for p in per.values() for r in p]
    cands = [(m, f) for m in (False, True) if (f := fit(pooled, m))]
    if not cands:
        return robot, {"status": "failed", "reason": "fewer than 10 usable scan pairs over all runs",
                       "runs": sorted(per)}
    mirror, best = min(cands, key=lambda mf: mf[1]["_score"])
    runs_out = {}
    for label, p in per.items():
        own = fit(p, mirror)
        loo = fit([r for k, q in per.items() if k != label for r in q], mirror) if len(per) > 1 else None
        runs_out[label] = {"own_run_heading_deg": own and own["heading_deg"], "own_run_pairs": own and own["pairs"],
                           "leave_this_run_out_heading_deg": loo and loo["heading_deg"]}
    loo_dev = [abs((v["leave_this_run_out_heading_deg"] - best["heading_deg"] + 180) % 360 - 180)
               for v in runs_out.values() if v["leave_this_run_out_heading_deg"] is not None]
    best.pop("_score")
    return robot, {"status": "ok", "mirror": mirror, **best,
                   "max_leave_one_run_out_change_deg": round(max(loo_dev), 2) if loo_dev else None, "runs": runs_out}


def main():
    args = list(sys.argv[1:])
    if "--registry" in args:
        i = args.index("--registry"); del args[i:i + 2]
    out = Path(args[0])
    runs = {f"{Path(d).parent.parent.name}/{Path(d).parent.name}": Path(d) for d in args[1:]}
    found = sorted({p.name for d in runs.values() for p in (d / "gbp_inputs/inputs").iterdir() if p.is_dir()})
    robots = [r for r in found if r in REG["robots"]]     # MoCap lever arms come from the registry
    with ProcessPoolExecutor() as ex:
        res = dict(ex.map(robot_calibration, [(r, runs) for r in robots]))
    res.update({r: {"status": "failed", "reason": f"not in {REG_PATH.name} (no MoCap lever arm)"}
                for r in found if r not in REG["robots"]})
    doc = {"what": "lidar scan zero direction in the robot base frame (heading, deg; 180 = facing backwards), "
                   "one fixed value per robot", "method": __doc__.split("Method")[1].strip(),
           "registry": str(REG_PATH.relative_to(PUB.parent)) if REG_PATH.is_relative_to(PUB.parent) else REG_PATH.name,
           "mount_xy_m": MOUNT.tolist(), "pair_dt_s": PAIR_DT_S, "pair_every_s": PAIR_EVERY_S,
           "recordings": sorted(runs),
           "recording_windows_epoch_s": {k: [w / 1e9 for w in E.window(d / "truth")] for k, d in sorted(runs.items())},
           "robots": res}
    out.write_text(json.dumps(doc, indent=1) + "\n")
    for r, v in res.items():
        if v and v["status"] == "ok":
            print(f"{r}: {v['heading_deg']:6.2f} deg  pairs {v['pairs']:4d}  leave-one-run-out max change "
                  f"{v['max_leave_one_run_out_change_deg']} deg  mirror {v['mirror']}")
        else:
            print(f"{r}: {v and v.get('reason')}")


if __name__ == "__main__":
    main()
