#!/usr/bin/env python3
"""occgrid.py: merged 2D occupancy grid of a team, from a method's poses, scored against the same grid at MoCap poses.

  python3 -m pipeline.occgrid <method_dir> <inputs_dir> <truth_dir> [--robots agv100,agv101] [--align team|robot]
                              [--registry robots.json] [--calibration DIR|lidar.json] [--out <dir>]

<method_dir> holds <robot>/trajectory.{tum,json} (as written by pipeline.run); <inputs_dir> holds <robot>/scans.npz
and <robot>/odom_reint.tum. Every robot's own lidar scans are ray-cast into ONE log-odds grid at the method's poses;
the reference grid ray-casts exactly the same scans at MoCap poses. The two grids therefore differ only through the
poses (a broken merge shows up as doubled or phantom walls), not through each method's own map format. MoCap is used
only here, for scoring and for the alignment.

Steps:
 1. poses: estimate planarised jointly (one plane per merged map, as pipeline.evaluate.team), moved to the base point
    with the registry lever arms; truth likewise.
 2. alignment: --align team (default) fits ONE SE(2) between all robots' estimated and MoCap base positions over the
    evaluation window (a merged map must be right as a whole); --align robot fits one per robot (per-robot maps
    stacked, for methods without a shared frame; reported as such, not a collaborative map).
 3. scans: every scan_step-th scan inside the window, outside MoCap outages, with both an estimated pose (within
    tolerance) and a MoCap pose (within 50 ms). The same scan set builds both grids.
 4. lidar heading/beam order, as SLAM Toolbox: the MoCap-referenced calibration of the run's own MoCap session
    (pipeline.lidar_cal; leave-this-run-out for contributing runs), else this run's scan/odometry hand-eye fit with
    the SLAM Toolbox gate, else another session's value (flagged CROSS-SESSION); robots with none are excluded. Mount position from robots.json cad_base_to_sensor.laser.
 5. ray casting: per scan, cells along each beam (sampled at half a cell) are free, the end cell is occupied; a cell
    counts once per scan and occupied wins. Beams without a return are skipped. Log-odds +0.85 / -0.40, clamped to
    [-2, 3.5]; occupied if p > 0.65, free if p < 0.35, else unknown.
 6. metrics (estimate vs reference):
    * occupied IoU (exact cells) and occupied precision/recall within 5 cm and 10 cm (distance transform);
    * conflict rate: share of cells known in both grids where one says occupied and the other free;
    * known-cell agreement (same class among cells known in both) and known-area ratio.
 Writes occgrid.json, occgrid.png, and ROS map_server maps estimate.pgm/.yaml and reference.pgm/.yaml in --out.
"""
import argparse
import json
import math
import sys
from pathlib import Path
from types import SimpleNamespace

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from pipeline import evaluate as E, lidar as LID, map2d as M, tum  # noqa: E402

REPO = Path(__file__).resolve().parents[2]
REGISTRY = REPO / "publication/pipeline/robots.json"
DEFAULTS = dict(res_m=0.05, scan_step=5, rmin=0.30, rmax=6.0, tolerance_ms=250.0, truth_tol_ms=50.0,
                l_occ=0.85, l_free=-0.40, l_min=-2.0, l_max=3.5, p_occ=0.65, p_free=0.35, margin_m=0.5)


def heading(robot, scans, inputs_dir, mount, calibration, run_label=None):
    """(heading_rad, mirror, source) for robot's lidar, or (None, None, reason).

    calibration: a directory with sessions.json (default; pipeline.lidar_cal picks the run's MoCap session from its scan
    times and the leave-this-run-out value for contributing runs), or one calibration file used for every run (then
    run_label selects the leave-this-run-out value). Then this run's odometry fit (gated), then another session's value
    (flagged CROSS-SESSION)."""
    from pipeline import lidar_cal
    calibration = Path(calibration)
    t0_s, t1_s = float(scans["t_ns"][0]) / 1e9, float(scans["t_ns"][-1]) / 1e9
    if calibration.is_dir():
        h = lidar_cal.heading(robot, t0_s, t1_s, calibration)
        if h is not None:
            return h["phi_rad"], h["mirror"], h["source"]
    else:
        cal = json.loads(calibration.read_text())["robots"].get(robot, {})
        if cal.get("status") == "ok":
            loo = (cal.get("runs") or {}).get(run_label or "", {}).get("leave_this_run_out_heading_deg")
            if loo is not None:
                return math.radians(loo), bool(cal["mirror"]), f"MoCap calibration {calibration.name}, leave-{run_label}-out"
            return cal["heading_rad"], bool(cal["mirror"]), f"MoCap calibration {calibration.name}"
    from pipeline.adapters.slam_toolbox import _read_odom
    odom = Path(inputs_dir) / robot / "odom_reint.tum"
    fit = None
    if odom.is_file():
        t, pose = _read_odom(odom)
        cfg = dict(LID.DEFAULTS)
        fit = LID.LidarRobot(SimpleNamespace(t=t, pose=pose, kf=np.arange(len(t))), scans, mount, cfg).calibrate()
        if not (fit["mirror"] is None or fit["pairs"] < cfg["min_calib_pairs"]
                or fit["rot_rms_rad"] > math.radians(cfg["max_calib_rot_rms_deg"])):
            return fit["phi_rad"], bool(fit["mirror"]), f"this run's scan/odometry hand-eye fit ({fit['pairs']} pairs)"
    if calibration.is_dir():
        h = lidar_cal.cross_session(robot, t0_s, t1_s, calibration)
        if h is not None:
            return h["phi_rad"], h["mirror"], h["source"]
    why = "no odom_reint.tum" if fit is None else \
        f"odometry fit fails the gate (pairs={fit['pairs']}, rot_rms_deg={math.degrees(fit['rot_rms_rad']):.2f})"
    return None, None, f"no independent MoCap calibration and {why}"


class Grid:
    def __init__(self, lo, hi, cfg):
        self.cfg, self.res = cfg, cfg["res_m"]
        self.origin = np.floor(np.asarray(lo) / self.res) * self.res
        self.shape = tuple((np.ceil((np.asarray(hi) - self.origin) / self.res).astype(int) + 1)[::-1])   # (rows=y, cols=x)
        self.L = np.zeros(self.shape, np.float32)

    def cells(self, P):
        ij = np.floor((P - self.origin) / self.res).astype(np.int64)
        ok = (ij[:, 0] >= 0) & (ij[:, 1] >= 0) & (ij[:, 0] < self.shape[1]) & (ij[:, 1] < self.shape[0])
        return ij[:, 1] * self.shape[1] + ij[:, 0], ok

    def add_scan(self, sensor_xy, ends):
        """sensor_xy (2,), ends (N,2) beam end points in the map frame."""
        if not len(ends):
            return
        d = ends - sensor_xy; r = np.linalg.norm(d, axis=1)
        step = self.res / 2
        n = np.maximum((r / step).astype(int), 1)
        k = np.repeat(np.arange(len(ends)), n)
        s = (np.arange(n.sum()) - np.repeat(np.cumsum(n) - n, n)) * step
        free_pts = sensor_xy + d[k] * (s / r[k])[:, None]
        occ, ok_o = self.cells(ends); occ = np.unique(occ[ok_o])
        free, ok_f = self.cells(free_pts); free = np.setdiff1d(np.unique(free[ok_f]), occ, assume_unique=True)
        flat = self.L.reshape(-1)
        flat[free] += self.cfg["l_free"]; flat[occ] += self.cfg["l_occ"]
        touched = np.concatenate([free, occ])
        flat[touched] = np.clip(flat[touched], self.cfg["l_min"], self.cfg["l_max"])

    def classes(self):
        """1 occupied, 0 free, -1 unknown."""
        p = 1 / (1 + np.exp(-self.L))
        c = np.full(self.shape, -1, np.int8)
        c[p > self.cfg["p_occ"]] = 1; c[p < self.cfg["p_free"]] = 0
        return c

    def write_ros(self, path):
        """map_server PGM (occupied 0, free 254, unknown 205; row 0 = top = max y) + YAML."""
        c = self.classes()
        img = np.where(c == 1, 0, np.where(c == 0, 254, 205)).astype(np.uint8)[::-1]
        path = Path(path)
        with open(path.with_suffix(".pgm"), "wb") as f:
            f.write(f"P5\n{img.shape[1]} {img.shape[0]}\n255\n".encode()); f.write(img.tobytes())
        path.with_suffix(".yaml").write_text(
            f"image: {path.with_suffix('.pgm').name}\nresolution: {self.res}\n"
            f"origin: [{self.origin[0]:.4f}, {self.origin[1]:.4f}, 0.0]\nnegate: 0\n"
            f"occupied_thresh: {self.cfg['p_occ']}\nfree_thresh: {self.cfg['p_free']}\nmode: trinary\n")


def compare(est, ref, res):
    """Grid metrics; works for 2D grids and 3D voxel arrays (known extent then in m3 under known_volume_m3)."""
    from scipy.ndimage import distance_transform_edt
    eo, ro = est == 1, ref == 1
    known = (est >= 0) & (ref >= 0)
    d_ref = distance_transform_edt(~ro) * res; d_est = distance_transform_edt(~eo) * res
    pr = lambda d, m, tol: float(np.mean(d[m] <= tol + 1e-9)) if m.any() else None   # noqa: E731
    return {
        "occupied_cells": {"estimate": int(eo.sum()), "reference": int(ro.sum())},
        "occupied_iou": float((eo & ro).sum() / max((eo | ro).sum(), 1)),
        "occupied_precision": {"within_5cm": pr(d_ref, eo, 0.05), "within_10cm": pr(d_ref, eo, 0.10)},
        "occupied_recall": {"within_5cm": pr(d_est, ro, 0.05), "within_10cm": pr(d_est, ro, 0.10)},
        "conflict_rate": float((((est == 1) & (ref == 0)) | ((est == 0) & (ref == 1)))[known].mean()) if known.any() else None,
        "known_agreement": float((est == ref)[known].mean()) if known.any() else None,
        ("known_area_m2" if est.ndim == 2 else "known_volume_m3"):
            {"estimate": float((est >= 0).sum() * res ** est.ndim), "reference": float((ref >= 0).sum() * res ** est.ndim)},
    }


def team_poses(method_dir, truth_dir, robots, align, reg, cfg):
    """Steps 1-2: per robot, the estimate (planarised jointly, base point) aligned to MoCap with one SE(2) for the team
    (align="team") or one per robot ("robot"), and the MoCap base poses. Returns (per, metas, (t0, t1), robots);
    per[r] has t, exy, eyaw, tg, gxy, gyaw, matched and either axy/ayaw/ate_m or excluded."""
    method_dir, truth_dir = Path(method_dir), Path(truth_dir)
    robots = robots or sorted(p.parent.name for p in method_dir.glob("*/trajectory.tum"))
    loaded = {r: tum.read(method_dir / r) for r in robots}
    metas = [m for *_, m in loaded.values()]
    allt = np.concatenate([v[0] for v in loaded.values()])
    xy_all, yaw_all, _ = E.planarise(allt, np.vstack([v[1] for v in loaded.values()]),
                                     np.vstack([v[2] for v in loaded.values()]), metas[0])
    t0, t1 = E.window(truth_dir); tol = int(cfg["tolerance_ms"] * 1e6)
    grid10 = np.arange(t0, t1, 100_000_000, dtype=np.int64)
    per, A, B, owner, k = {}, [], [], [], 0
    for r, (t, P, Q, meta) in loaded.items():
        n = len(t); exy, eyaw = xy_all[k:k + n], yaw_all[k:k + n]; k += n
        arms = reg["robots"][r]["lever_arm_from_pivot_m"]
        exy, eyaw = M.to_base(exy, eyaw, arms[meta["frame"]], arms["base"])
        tg, gxy, gyaw = E.load_truth(truth_dir, r)
        gxy, gyaw = M.to_base(gxy, gyaw, [0.0, 0.0], arms["base"])
        bad = np.zeros(len(grid10), bool)
        for lo, hi in E.outages(truth_dir, r):
            bad |= (grid10 >= lo) & (grid10 < hi)
        gi, gok = E.associate(grid10, tg, tol); ei, eok = E.associate(grid10, t, tol)
        m = gok & eok & ~bad
        per[r] = dict(t=t, exy=exy, eyaw=eyaw, tg=tg, gxy=gxy, gyaw=gyaw, matched=int(m.sum()))
        A.append(exy[ei[m]]); B.append(gxy[gi[m]]); owner += [r] * int(m.sum())
    A, B, owner = np.vstack(A), np.vstack(B), np.asarray(owner)
    for r in robots:
        sel = owner == r if align == "robot" else np.ones(len(owner), bool)
        if sel.sum() < 10:
            per[r]["excluded"] = "too few matched poses for the alignment"; continue
        _, Rm, tv = E.umeyama2(A[sel], B[sel], False)
        p = per[r]; p["axy"] = p["exy"] @ Rm.T + tv; p["ayaw"] = p["eyaw"] + math.atan2(Rm[1, 0], Rm[0, 0])
        e = A[owner == r] @ Rm.T + tv - B[owner == r]
        p["ate_m"] = float(np.sqrt(np.mean(np.sum(e ** 2, 1)))) if len(e) else None
    return per, metas, (t0, t1), robots


def build(method_dir, inputs_dir, truth_dir, robots=None, align="team", registry=REGISTRY, calibration=None,
          out=None, run_label=None, **over):
    cfg = {**DEFAULTS, **over}
    from pipeline import lidar_cal
    calibration = Path(calibration or lidar_cal.CAL_DIR)
    method_dir, inputs_dir, truth_dir = Path(method_dir), Path(inputs_dir), Path(truth_dir)
    out = Path(out or method_dir / f"occgrid_{align}"); out.mkdir(parents=True, exist_ok=True)
    reg = json.loads(Path(registry).read_text())
    mount = np.asarray(reg["cad_base_to_sensor"]["laser"]["xyz"][:2], float)
    per, metas, (t0, t1), robots = team_poses(method_dir, truth_dir, robots, align, reg, cfg)
    tol = int(cfg["tolerance_ms"] * 1e6)

    # scans and lidar calibration
    placed = {}
    for r in robots:
        p = per[r]
        if "excluded" in p:
            continue
        scans = dict(np.load(inputs_dir / r / "scans.npz"))
        h, mirror, src = heading(r, scans, inputs_dir, mount, calibration, run_label)
        p["lidar"] = {"heading_deg": None if h is None else math.degrees(h), "mirror": mirror, "source": src}
        if h is None:
            p["excluded"] = src; continue
        st = scans["t_ns"].astype(np.int64)
        idx = np.arange(0, len(st), cfg["scan_step"]); idx = idx[(st[idx] >= t0) & (st[idx] <= t1)]
        for lo, hi in E.outages(truth_dir, r):
            idx = idx[~((st[idx] >= lo) & (st[idx] < hi))]
        gp, ga = M.interp_pose(st[idx], p["tg"], p["gxy"], p["gyaw"], int(cfg["truth_tol_ms"] * 1e6))
        ep, ea = M.interp_pose(st[idx], p["t"], p["axy"], p["ayaw"], tol)
        both = ~np.isnan(ga) & ~np.isnan(ea)
        p["scans"] = {"in_window": int(len(idx)), "used": int(both.sum()), "step": cfg["scan_step"]}
        placed[r] = (scans, idx[both], (gp[both], ga[both]), (ep[both], ea[both]), h, mirror)

    if not placed:
        result = {"status": "failed", "reason": "no robot with poses and lidar calibration", "per_robot": _public(per)}
        (out / "occgrid.json").write_text(json.dumps(result, indent=1) + "\n"); return result
    ext = np.vstack([np.vstack([g[0], e[0]]) for _, _, g, e, _, _ in placed.values()])
    lo = ext.min(0) - cfg["rmax"] - cfg["margin_m"]; hi = ext.max(0) + cfg["rmax"] + cfg["margin_m"]
    G_ref, G_est = Grid(lo, hi, cfg), Grid(lo, hi, cfg)
    for r, (scans, idx, gpose, epose, h, mirror) in placed.items():
        for k, i in enumerate(idx):
            local = LID.points(scans, i, cfg["rmax"], mirror, cfg["rmin"]) @ M.rot(h).T + mount
            for G, (pp, aa) in ((G_ref, gpose), (G_est, epose)):
                R = M.rot(aa[k]); G.add_scan(R @ mount + pp[k], local @ R.T + pp[k])
    cref, cest = G_ref.classes(), G_est.classes()
    metrics = compare(cest, cref, cfg["res_m"])
    G_ref.write_ros(out / "reference"); G_est.write_ros(out / "estimate")
    result = {"status": "ok", "algorithm": metas[0]["algorithm"], "align": align,
              "robots_used": list(placed), "robots_excluded": {r: p["excluded"] for r, p in per.items() if "excluded" in p},
              "window_epoch_s": [t0 / 1e9, t1 / 1e9], "grid": {"res_m": cfg["res_m"], "origin_xy_m": G_ref.origin.tolist(),
                                                               "shape_rows_cols": [int(v) for v in G_ref.shape]},
              "config": cfg, "calibration_file": Path(calibration).name, "run_label": run_label, **metrics, "per_robot": _public(per)}
    (out / "occgrid.json").write_text(json.dumps(result, indent=1) + "\n")
    plot(cref, cest, G_ref, result, out / "occgrid.png")
    return result


def _public(per):
    keep = ("matched", "ate_m", "lidar", "scans", "excluded")
    return {r: {k: v for k, v in p.items() if k in keep} for r, p in per.items()}


def plot(cref, cest, G, result, path):
    try:
        import matplotlib; matplotlib.use("Agg"); import matplotlib.pyplot as plt
    except ImportError:
        return
    occ = (cref == 1) | (cest == 1)
    rows, cols = np.where(occ | (cref == 0) | (cest == 0))
    if not len(rows):
        return
    r0, r1, c0, c1 = rows.min(), rows.max() + 1, cols.min(), cols.max() + 1
    ext = [G.origin[0] + c0 * G.res, G.origin[0] + c1 * G.res, G.origin[1] + r0 * G.res, G.origin[1] + r1 * G.res]

    def grey(c):
        return np.where(c == 1, 0.1, np.where(c == 0, 1.0, 0.82))[r0:r1, c0:c1]
    diff = np.ones((r1 - r0, c1 - c0, 3)) * 0.97
    e, f = (cest == 1)[r0:r1, c0:c1], (cref == 1)[r0:r1, c0:c1]
    diff[e & f] = (0.15, 0.15, 0.15)
    diff[f & ~e] = np.array([0x25, 0x7d, 0xe0]) / 255     # reference only (blue)
    diff[e & ~f] = np.array([0xf4, 0x72, 0x30]) / 255     # estimate only (orange)
    fig, ax = plt.subplots(1, 3, figsize=(15, 5.4))
    ax[0].imshow(grey(cref), cmap="gray", vmin=0, vmax=1, origin="lower", extent=ext, interpolation="nearest")
    ax[0].set_title("reference: scans at MoCap poses", fontsize=9, loc="left")
    ax[1].imshow(grey(cest), cmap="gray", vmin=0, vmax=1, origin="lower", extent=ext, interpolation="nearest")
    ax[1].set_title(f"estimate: scans at {result['algorithm']} poses ({result['align']} alignment)", fontsize=9, loc="left")
    ax[2].imshow(diff, origin="lower", extent=ext, interpolation="nearest")
    pr, rc = result["occupied_precision"]["within_5cm"], result["occupied_recall"]["within_5cm"]
    ax[2].set_title(f"occupied cells: both (dark), reference only (blue), estimate only (orange)\n"
                    f"IoU {result['occupied_iou']:.2f}, precision/recall within 5 cm {pr:.0%}/{rc:.0%}, "
                    f"conflicts {result['conflict_rate']:.1%}", fontsize=9, loc="left")
    for a in ax:
        a.set_aspect("equal"); a.set_xlabel("x (m)")
    ax[0].set_ylabel("y (m)")
    fig.tight_layout(); fig.savefig(path, dpi=140); plt.close(fig)


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("method_dir", type=Path); ap.add_argument("inputs_dir", type=Path); ap.add_argument("truth_dir", type=Path)
    ap.add_argument("--robots"); ap.add_argument("--align", choices=("team", "robot"), default="team")
    ap.add_argument("--registry", type=Path, default=REGISTRY)
    ap.add_argument("--calibration", type=Path, help="calibration dir with sessions.json (default: the repo's) or one file")
    ap.add_argument("--out", type=Path)
    ap.add_argument("--run-label", help="this recording's label in the calibration file (leave-this-run-out heading)")
    ap.add_argument("--scan-step", type=int, default=DEFAULTS["scan_step"])
    a = ap.parse_args(argv)
    r = build(a.method_dir, a.inputs_dir, a.truth_dir, a.robots.split(",") if a.robots else None, a.align,
              a.registry, a.calibration, a.out, a.run_label, scan_step=a.scan_step)
    print(json.dumps({k: r.get(k) for k in ("status", "algorithm", "align", "robots_used", "robots_excluded",
                                            "occupied_iou", "occupied_precision", "occupied_recall", "conflict_rate",
                                            "known_agreement")}, indent=1))
    return r


if __name__ == "__main__":
    main()
