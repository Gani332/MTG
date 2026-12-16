#!/usr/bin/env python3
"""evaluate.py: score any adapter's trajectory against MoCap truth with the frozen planar rules.

  python3 -m pipeline.evaluate <traj_dir> <truth_dir> <registry.json> [--out <dir>] [--tolerances-ms 45 100 250 500]

<traj_dir>   trajectory.tum + trajectory.json (pipeline.tum)
<truth_dir>  make_real_truth.py output (truth_floor.csv, gt_outages.json, floor_plane.json) + the extract's
             s4_timing_recheck.json (evaluation window) copied or linked beside it
<registry>   pipeline/robots.json: per-robot lever arms of each sensor frame from the MoCap pivot (metres, robot
             body: x forward, y left)

Steps (no estimator output ever enters the truth):
 1. truth: floor-frame MoCap (x, y, yaw) for the robot, moved to the estimated sensor's point by its lever arm
 2. estimate: planarised. If not already planar, the floor normal is the mean of the declared up axis rotated into
    the estimator's world, x/y are the positions in that plane and yaw is the declared forward axis. The PCA normal of
    the positions is reported beside it as a check (a mirrored plane or a wrong up axis shows up there).
 3. score: trajectory.evaluate (SE(2)-aligned ATE on a 10 Hz grid, no gap bridging, 1 s RPE, coverage) at each
    interpolation tolerance; GT outage windows excluded. Headline = 250 ms.
 4. extra: Sim(2) ATE (scale-aligned) for every run, reported as the headline only when metric=false.
 Writes result.json, result.md and xy.png in --out (default <traj_dir>/eval).
"""
import argparse
import csv
import json
import math
import sys
from datetime import datetime, timezone
from pathlib import Path

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from trajectory import evaluate as frozen_evaluate  # noqa: E402
from pipeline import tum  # noqa: E402

PATH_STEP_NS = 1_000_000_000   # path-length ratio grid (1 s); see main()


def ns_of(s):
    sec, _, frac = s.partition(".")
    return int(sec) * 10**9 + int((frac + "000000000")[:9])


def load_truth(truth_dir, robot):
    t, xy, yaw = [], [], []
    with open(truth_dir / "truth_floor.csv") as f:
        for r in csv.DictReader(f):
            if r["slot"] == robot:
                t.append(ns_of(r["clock_s"])); xy.append((float(r["x_m"]), float(r["y_m"]))); yaw.append(float(r["yaw_rad"]))
    if not t:
        raise SystemExit(f"no truth for {robot}")
    o = np.argsort(t, kind="stable")
    return np.asarray(t, np.int64)[o], np.asarray(xy)[o], np.asarray(yaw)[o]


def reference_arms(reg, robot, truth_dir):
    """Lever arms (sensor origins relative to the MoCap pivot) for placing the MoCap REFERENCE of one recording.

    A robots.json `mocap_assets` entry whose UTC validity contains the recording's evaluation window may carry its own
    `reference_lever_arm_from_pivot_m`: used when a Motive rigid body was rebuilt (its origin moved on the robot) while
    the physical sensors and tag cube did not. Otherwise the robot's `lever_arm_from_pivot_m`. Scoring code uses this;
    graph code (fleet/gbp.py, fleet/online.py) keeps `lever_arm_from_pivot_m` as physical tag/sensor geometry."""
    rr = reg["robots"][robot] if "robots" in reg else reg[robot]
    refs = [a for a in rr.get("mocap_assets") or [] if a.get("reference_lever_arm_from_pivot_m")]
    if not refs:
        return rr["lever_arm_from_pivot_m"]
    t0, t1 = window(Path(truth_dir))
    for a in refs:
        ref = a["reference_lever_arm_from_pivot_m"]
        lo, hi = (None if v is None else datetime.fromisoformat(v).replace(tzinfo=timezone.utc).timestamp() * 1e9
                  for v in a["valid_utc"])
        if (lo is None or lo <= t0) and (hi is None or t1 <= hi):
            return ref
    return rr["lever_arm_from_pivot_m"]


def window(truth_dir):
    for name in ("evaluation_window.json", "s4_timing_recheck.json"):
        p = truth_dir / name
        if p.exists():
            w = json.loads(p.read_text())["evaluation_window"]
            return int(round(w["start_epoch"] * 1e9)), int(round(w["end_epoch"] * 1e9))
    w = json.loads((truth_dir / "floor_plane.json").read_text())["evaluation_window_epoch_s"]
    return int(round(w[0] * 1e9)), int(round(w[1] * 1e9))


def outages(truth_dir, robot):
    p = truth_dir / "gt_outages.json"
    if not p.exists():
        return []
    g = json.loads(p.read_text())
    spans = g.get("fleet_windows_epoch_s", []) + g.get("per_robot_gaps_epoch_s", {}).get(robot, [])
    return [(int(a * 1e9), int(b * 1e9)) for a, b in spans]


def planarise(t, P, Q, meta):
    R = tum.quat_to_R(Q)
    f = R @ np.asarray(meta["forward_axis"], float)
    if meta["planar"]:
        return P[:, :2].copy(), np.arctan2(f[:, 1], f[:, 0]), {
            "method": "declared planar", "basis": {"c": [0.0, 0.0, 0.0], "e1": [1.0, 0.0, 0.0],
                                                   "e2": [0.0, 1.0, 0.0], "n": [0.0, 0.0, 1.0]}}
    up = R @ np.asarray(meta["up_axis"], float)
    n = up.mean(0); n /= np.linalg.norm(n)
    c = P.mean(0)
    w, v = np.linalg.eigh(np.cov((P - c).T))
    n_pca = v[:, 0] * np.sign(v[:, 0] @ n)
    e1 = f[0] - (f[0] @ n) * n; e1 /= np.linalg.norm(e1)
    e2 = np.cross(n, e1)
    xy = np.stack([(P - c) @ e1, (P - c) @ e2], 1)
    yaw = np.arctan2(f @ e2, f @ e1)
    height = (P - c) @ n
    info = {"method": "declared up axis", "up_spread_deg": float(np.degrees(np.arccos(np.clip(up @ n, -1, 1))).max()),
            "pca_normal_vs_up_deg": float(np.degrees(np.arccos(np.clip(abs(n_pca @ n), -1, 1)))),
            "pca_eigen_ratio": float(w[0] / max(w[1], 1e-12)),
            "height_std_m": float(height.std()), "height_range_m": float(np.ptp(height)),
            "basis": {"c": c.tolist(), "e1": e1.tolist(), "e2": e2.tolist(), "n": n.tolist()}}
    return xy, yaw, info


def associate(t_ref, t_est, tol):
    i = np.clip(np.searchsorted(t_est, t_ref), 1, len(t_est) - 1)
    j = np.where(np.abs(t_est[i - 1] - t_ref) <= np.abs(t_est[i] - t_ref), i - 1, i)
    ok = (np.abs(t_est[j] - t_ref) <= tol) & (t_ref >= t_est[0]) & (t_ref <= t_est[-1])
    return j, ok


def umeyama2(A, B, scale):
    """B ~ s R A + t (2D). Returns s, R, t."""
    ma, mb = A.mean(0), B.mean(0)
    X, Y = A - ma, B - mb
    U, S, Vt = np.linalg.svd(np.einsum("ni,nj->ij", Y, X) / len(A))
    D = np.diag([1, np.sign(np.linalg.det(U @ Vt))])
    Rm = U @ D @ Vt
    s = float(np.trace(np.diag(S) @ D) / (X ** 2).sum(1).mean()) if scale else 1.0
    return s, Rm, mb - s * Rm @ ma


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("traj", type=Path); ap.add_argument("truth", type=Path); ap.add_argument("registry", type=Path)
    ap.add_argument("--out", type=Path)
    ap.add_argument("--tolerances-ms", type=float, nargs="+", default=[45, 100, 250, 500])
    ap.add_argument("--headline-ms", type=float, default=250)
    a = ap.parse_args(argv)
    out = a.out or a.traj / "eval"; out.mkdir(parents=True, exist_ok=True)

    t, P, Q, meta = tum.read(a.traj)
    robot, frame = meta["robot"], meta["frame"]
    reg = json.loads(a.registry.read_text())
    dx, dy = reference_arms(reg, robot, a.truth)[frame]
    tg, gxy, gyaw = load_truth(a.truth, robot)
    c, s = np.cos(gyaw), np.sin(gyaw)
    gxy = gxy + np.stack([c * dx - s * dy, s * dx + c * dy], 1)
    exy, eyaw, plane = planarise(t, P, Q, meta)
    t0, t1 = window(a.truth)
    invalid = outages(a.truth, robot)

    ref = [(int(tg[i]), float(gxy[i, 0]), float(gxy[i, 1]), float(gyaw[i])) for i in range(len(tg))]
    est = [(int(t[i]), float(exy[i, 0]), float(exy[i, 1]), float(eyaw[i])) for i in range(len(t))]
    runs = {}
    for tol in a.tolerances_ms:
        runs[f"{tol:g}ms"] = frozen_evaluate(robot, ref, est, (t0, t1), invalid, int(tol * 1e6))

    # alignment for the plot and Sim(2): truth on the same 10 Hz grid as the frozen scorer
    grid = np.arange(t0, t1, 100_000_000, dtype=np.int64)
    gi, gok = associate(grid, tg, int(a.headline_ms * 1e6))
    ei, eok = associate(grid, t, int(a.headline_ms * 1e6))
    bad = np.zeros(len(grid), bool)
    for lo, hi in invalid:
        bad |= (grid >= lo) & (grid < hi)
    m = gok & eok & ~bad
    extra = {"matched_grid_points": int(m.sum())}
    if m.sum() >= 3:
        A, B = exy[ei[m]], gxy[gi[m]]
        for name, sc in (("se2", False), ("sim2", True)):
            sk, Rk, tk = umeyama2(A, B, sc)
            err = np.linalg.norm(sk * np.einsum("ij,nj->ni", Rk, A) + tk - B, axis=1)
            extra[name] = {"ate_rmse_m": float(np.sqrt((err ** 2).mean())), "ate_max_m": float(err.max()),
                           "scale": sk, "rotation_deg": float(np.degrees(math.atan2(Rk[1, 0], Rk[0, 0])))}
        # path length on a 1 s grid, summed only over consecutive valid samples: at 10 Hz, estimator jitter adds
        # length without displacement (RTAB-Map VO read 1.3x at 10 Hz but 0.99-1.05x over 1-20 s windows)
        g1 = np.arange(t0, t1, PATH_STEP_NS, dtype=np.int64)
        gi1, gok1 = associate(g1, tg, int(a.headline_ms * 1e6))
        ei1, eok1 = associate(g1, t, int(a.headline_ms * 1e6))
        m1 = gok1 & eok1
        for lo, hi in invalid:
            m1 &= ~((g1 >= lo) & (g1 < hi))
        step = m1[1:] & m1[:-1]
        path_gt = float(np.linalg.norm(np.diff(gxy[gi1], axis=0), axis=1)[step].sum())
        path_est = float(np.linalg.norm(np.diff(exy[ei1], axis=0), axis=1)[step].sum())
        extra["path_length_m"] = {"truth": path_gt, "estimate": path_est, "step_s": PATH_STEP_NS / 1e9,
                                  "ratio": path_est / path_gt if path_gt else None}
        dyaw_g = np.unwrap(gyaw[gi[m]]); dyaw_e = np.unwrap(eyaw[ei[m]])
        tg_ = dyaw_g[-1] - dyaw_g[0]
        extra["total_yaw_deg"] = {"truth": float(np.degrees(tg_)), "estimate": float(np.degrees(dyaw_e[-1] - dyaw_e[0])),
                                  "ratio": float((dyaw_e[-1] - dyaw_e[0]) / tg_) if abs(tg_) > 1e-6 else None}
        try:
            import matplotlib; matplotlib.use("Agg"); import matplotlib.pyplot as plt
            sk, Rk, tk = umeyama2(A, B, not meta["metric"])
            al = sk * np.einsum("ij,nj->ni", Rk, exy) + tk
            fig, ax = plt.subplots(figsize=(6, 5))
            inw = (tg >= t0) & (tg <= t1)
            ax.plot(gxy[inw, 0], gxy[inw, 1], "k-", lw=1, label=f"MoCap ({frame} point)")
            ew = (t >= t0) & (t <= t1)
            ax.plot(al[ew, 0], al[ew, 1], "-", lw=1, color="tab:orange", label=f"{meta['algorithm']} ({'Sim2' if not meta['metric'] else 'SE2'} aligned)")
            ax.set_aspect("equal"); ax.legend(fontsize=8); ax.set_xlabel("x (m, floor frame)"); ax.set_ylabel("y (m)")
            hl = runs[f"{a.headline_ms:g}ms"]
            ax.set_title(f"{robot} {meta['algorithm']}: ATE {hl['planar_ate_rmse_m'] or float('nan'):.3f} m, "
                         f"coverage {hl['sample_coverage'] or 0:.0%}", fontsize=9)
            fig.tight_layout(); fig.savefig(out / "xy.png", dpi=130); plt.close(fig)
        except ImportError:
            pass

    hl = runs[f"{a.headline_ms:g}ms"]
    headline = {"metric": "planar ATE (SE2-aligned), frozen trajectory.evaluate" if meta["metric"] else
                "Sim2-aligned ATE (scale-free estimator)",
                "ate_rmse_m": hl["planar_ate_rmse_m"] if meta["metric"] else extra.get("sim2", {}).get("ate_rmse_m"),
                "coverage": hl["sample_coverage"], "rpe_1s_m": hl["rpe_1s_rmse_m"], "rpe_1s_deg": hl["rpe_1s_rmse_deg"],
                "tolerance_ms": a.headline_ms}
    result = {"robot": robot, "algorithm": meta["algorithm"], "frame": frame, "lever_arm_m": [dx, dy],
              "window_epoch_s": [t0 / 1e9, t1 / 1e9], "excluded_spans": len(invalid), "plane": plane,
              "headline": headline, "by_tolerance": runs, "alignment": extra,
              "estimate_poses": int(len(t)), "estimate_span_s": float((t[-1] - t[0]) / 1e9)}
    (out / "result.json").write_text(json.dumps(result, indent=1) + "\n")
    fmt = lambda v, f=".3f": "—" if v is None else format(v, f)
    md = [f"# {robot} — {meta['algorithm']} ({frame} frame)", "",
          f"**Headline** ({headline['metric']}, {a.headline_ms:g} ms): ATE {fmt(headline['ate_rmse_m'])} m, "
          f"coverage {fmt(headline['coverage'], '.1%')}, RPE(1 s) {fmt(headline['rpe_1s_m'])} m / {fmt(headline['rpe_1s_deg'], '.2f')}°", "",
          "| tolerance | ATE (m) | coverage | RPE 1 s (m) | RPE 1 s (°) |", "|---|---|---|---|---|"]
    for k, r in runs.items():
        md.append(f"| {k} | {fmt(r['planar_ate_rmse_m'])} | {fmt(r['sample_coverage'], '.1%')} | {fmt(r['rpe_1s_rmse_m'])} | {fmt(r['rpe_1s_rmse_deg'], '.2f')} |")
    if "sim2" in extra:
        md += ["", f"Sim(2): ATE {extra['sim2']['ate_rmse_m']:.3f} m at scale {extra['sim2']['scale']:.3f}; "
               f"path length ratio (1 s grid) {fmt(extra['path_length_m']['ratio'])}; total-yaw ratio {fmt(extra['total_yaw_deg']['ratio'])}."]
    md += ["", f"Plane: {json.dumps(plane)}"]
    (out / "result.md").write_text("\n".join(md) + "\n")
    print("\n".join(md[:3]))
    return result


def team(traj_dirs, truth_dir, registry, out, tolerance_ms=250.0):
    """Score robots that share ONE map frame (a merged collaborative map) with ONE SE(2) alignment.

    traj_dirs: trajectory dirs of the robots in one shared_frame_group. The estimates are planarised jointly (one floor
    plane and up direction for the whole map, since a merged map has a single frame), sampled on the frozen 10 Hz grid
    of the evaluation window with no gap bridging, and passed to score.score, which fits a single rigid transform to
    all robots at once. A wrongly merged map cannot be fitted by one transform, so its team ATE stays large even when
    each robot's own trajectory looks good. Per-robot errors under that same alignment are reported beside it.
    """
    from score import score as frozen_team_score
    reg = json.loads(Path(registry).read_text())
    truth_dir, out = Path(truth_dir), Path(out)
    out.mkdir(parents=True, exist_ok=True)
    loaded = [tum.read(d) for d in traj_dirs]
    metas = [m for *_, m in loaded]
    if any(m["frame"] != metas[0]["frame"] or m["up_axis"] != metas[0]["up_axis"] for m in metas):
        raise ValueError("team members must share frame and axis conventions")
    allP = np.vstack([P for _, P, _, _ in loaded]); allQ = np.vstack([Q for _, _, Q, _ in loaded])
    allt = np.concatenate([t for t, _, _, _ in loaded])
    xy_all, yaw_all, plane = planarise(allt, allP, allQ, metas[0])
    t0, t1 = window(truth_dir)
    grid = np.arange(t0, t1, 100_000_000, dtype=np.int64)
    tol = int(tolerance_ms * 1e6)
    rows, k = [], 0
    per_robot = {}
    tracks = {}                                     # for the overlay plot: full in-window estimate and truth per robot
    for (t, P, Q, meta) in loaded:
        n = len(t); exy = xy_all[k:k + n]; k += n
        robot = meta["robot"]
        dx, dy = reference_arms(reg, robot, truth_dir)[meta["frame"]]
        tg, gxy, gyaw = load_truth(truth_dir, robot)
        gxy = gxy + np.stack([np.cos(gyaw) * dx - np.sin(gyaw) * dy, np.sin(gyaw) * dx + np.cos(gyaw) * dy], 1)
        bad = np.zeros(len(grid), bool)
        for lo, hi in outages(truth_dir, robot):
            bad |= (grid >= lo) & (grid < hi)
        gi, gok = associate(grid, tg, tol)
        ei, eok = associate(grid, t, tol)
        for j in np.where(gok & ~bad)[0]:
            rows.append({"robot": robot, "t_ns": int(grid[j]), "gt_xy": gxy[gi[j]].tolist(),
                         "est_xy": exy[ei[j]].tolist() if eok[j] else None})
        per_robot[robot] = {"grid_with_truth": int((gok & ~bad).sum()), "matched": int((gok & eok & ~bad).sum())}
        tracks[robot] = (exy[(t >= t0) & (t <= t1)], gxy[(tg >= t0) & (tg <= t1)])
    res = frozen_team_score(rows)
    matched = [r for r in rows if r["est_xy"] is not None]
    if len(matched) >= 3:
        A = np.array([r["est_xy"] for r in matched]); B = np.array([r["gt_xy"] for r in matched])
        s_, R_, t_ = umeyama2(A, B, False)
        err = np.linalg.norm((R_ @ A.T).T + t_ - B, axis=1)
        for name in per_robot:
            m = np.array([r["robot"] == name for r in matched])
            per_robot[name]["ate_in_team_alignment_m"] = float(np.sqrt((err[m] ** 2).mean())) if m.any() else None
    result = {"robots": [m["robot"] for m in metas], "algorithm": metas[0]["algorithm"], "tolerance_ms": tolerance_ms,
              "team_score": res, "per_robot": per_robot, "plane": plane,
              "note": "one SE(2) alignment for all robots (frozen score.score); valid only for robots in one map frame"}
    (out / "team_result.json").write_text(json.dumps(result, indent=1) + "\n")
    if len(matched) >= 3:
        team_plot(tracks, R_, t_, result, reg, out / "team_overlay.png")
    return result


# Categorical colours in fixed order (validated light-surface palette, adjacent pairs pass colour-blind separation).
# A team plot shows one team, so robots take slots 1..n in team order; identity across plots is carried by the direct
# labels and legend (a fleet-wide fixed colour per robot fails separation once 6+ robots share the palette).
TEAM_COLOURS = ["#257de0", "#f47230", "#00b894", "#f2a600", "#ee7fac", "#008a17", "#6a4ce2", "#ec4647"]


def team_plot(tracks, R_, t_, result, reg, path):
    """Overlay of one shared map on MoCap: every robot's estimate moved by the SAME SE(2) alignment the team score
    uses, over its truth (both at the trajectory's own sensor point). Direct labels at each start plus a legend."""
    try:
        import matplotlib; matplotlib.use("Agg"); import matplotlib.pyplot as plt
    except ImportError:
        return
    fig, ax = plt.subplots(figsize=(6.4, 6.8))
    for slot, (robot, (est, gt)) in enumerate(tracks.items()):
        c = TEAM_COLOURS[slot % len(TEAM_COLOURS)]
        al = est @ R_.T + t_
        ate = result["per_robot"][robot].get("ate_in_team_alignment_m")
        ax.plot(gt[:, 0], gt[:, 1], color="#9c9c9c", lw=1.0, ls=(0, (4, 3)), zorder=1)
        lab = f"{robot}  ATE {ate * 100:.1f} cm" if ate is not None else robot
        ax.plot(al[:, 0], al[:, 1], color=c, lw=2.0, zorder=2, label=lab)
        if len(al):
            ax.plot(al[0, 0], al[0, 1], "o", ms=8, color=c, mec="white", mew=2, zorder=3)
            ax.annotate(robot, al[0], xytext=(8, 8), textcoords="offset points", fontsize=9, color="#333333")
    team = result["team_score"].get("planar_ate_rmse_m")
    ax.set_title(f"{result['algorithm']}: shared map of {'+'.join(r.replace('agv', '') for r in result['robots'])}"
                 + (f"\nteam ATE {team * 100:.1f} cm (one SE(2) alignment)" if team is not None else ""),
                 fontsize=10.5, color="#222222", loc="left")
    ax.set_aspect("equal"); ax.grid(color="#e6e6e6", lw=0.6); ax.set_axisbelow(True)
    for sp in ax.spines.values():
        sp.set_color("#cccccc")
    ax.tick_params(colors="#666666", labelsize=8)
    ax.set_xlabel("x (m, floor frame)", color="#666666"); ax.set_ylabel("y (m)", color="#666666")
    h, l = ax.get_legend_handles_labels()
    h.append(plt.Line2D([], [], color="#9c9c9c", lw=1.0, ls=(0, (4, 3)))); l.append("MoCap truth")
    ax.legend(h, l, loc="upper center", bbox_to_anchor=(0.5, -0.1), ncol=2, fontsize=8.5, frameon=False)
    fig.tight_layout(); fig.savefig(path, dpi=150); plt.close(fig)


if __name__ == "__main__":
    main()
