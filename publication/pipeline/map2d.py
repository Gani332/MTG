#!/usr/bin/env python3
"""map2d.py: score the 2D map a trajectory implies, against the same lidar scans placed at MoCap poses.

  python3 -m pipeline.map2d <traj_dir> <truth_dir> <registry.json> <scans.npz> [--calibration <lidar.json>] [--out <dir>]

Every method is mapped the same way: the robot's own lidar scans are placed at the method's estimated base poses.
The reference map is the same scans placed at MoCap base poses. Map quality therefore reflects only the poses, not
each method's own map format (occupancy grid, landmarks, mesh), so methods are comparable. MoCap is used only here,
for scoring.

Steps:
 1. estimate: planarised as in pipeline.evaluate, then moved from its declared frame's point to the base point with
    the registry lever arms (planar heading = the declared forward axis).
 2. alignment: one SE(2) fitted between estimated and MoCap base positions over the evaluation window (the same
    alignment as the planar ATE, but at the base point), applied to the whole estimated map.
 3. maps: every scan inside the window with an estimated pose within the tolerance and MoCap outside outages is
    placed twice (estimate, MoCap). The lidar heading and beam order come from the MoCap hand-eye calibration
    (agv_bringup/calibration/lidar), the mount position from robots.json cad_base_to_sensor.laser.
 4. metrics, on returns between min and max range:
    * point error: distance between each return's two placements (same beam, same scan): RMSE, median, p90.
      This is exact correspondence, no nearest-neighbour matching.
    * accuracy: estimated map -> reference map nearest-neighbour distance (median, share within 5 cm and 10 cm).
    * completeness: share of reference returns with an estimated return within 5 cm and 10 cm.
    * occupancy IoU of 5 cm cells hit by at least one return.
 Writes map2d.json and map2d.png in --out (default <traj_dir>/map2d).
"""
import argparse
import json
import sys
from pathlib import Path

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from pipeline import evaluate as E, lidar as LID, tum  # noqa: E402

REPO = Path(__file__).resolve().parents[2]
DEFAULT_CAL = REPO / "agv2_ws/src/agv_bringup/calibration/lidar/lidar_heading_mocap_20261207.json"
CELL_M = 0.05


def rot(yaw):
    c, s = np.cos(yaw), np.sin(yaw)
    return np.stack([np.stack([c, -s], -1), np.stack([s, c], -1)], -2)


def to_base(xy, yaw, lever_frame, lever_base):
    """Planar pose of the frame's point -> pose of the base point (same rigid body, same heading)."""
    d = np.asarray(lever_base, float) - np.asarray(lever_frame, float)
    return xy + np.einsum("nij,j->ni", rot(yaw), d), yaw


def interp_pose(t_q, t, xy, yaw, tol_ns):
    """Linear pose at query times; NaN where the nearest sample is further than tol or outside the span."""
    yaw = np.unwrap(yaw)
    i = np.clip(np.searchsorted(t, t_q), 1, len(t) - 1)
    ok = (t_q >= t[0]) & (t_q <= t[-1]) & (np.minimum(np.abs(t_q - t[i - 1]), np.abs(t[i] - t_q)) <= tol_ns)
    w = ((t_q - t[i - 1]) / np.maximum(t[i] - t[i - 1], 1))[:, None]
    p = xy[i - 1] * (1 - w) + xy[i] * w
    a = yaw[i - 1] * (1 - w[:, 0]) + yaw[i] * w[:, 0]
    p[~ok] = np.nan; a[~ok] = np.nan
    return p, a


def place(scans, idx, poses, yaws, heading, mirror, mount, rmin, rmax):
    """Returns (points (N,2), scan index per point) for the given scans at the given base poses."""
    pts, owner = [], []
    for k, i in enumerate(idx):
        p = LID.points(scans, i, rmax, mirror, rmin)
        p = p @ rot(heading).T + mount
        pts.append(p @ rot(yaws[k]).T + poses[k]); owner.append(np.full(len(p), k))
    return np.concatenate(pts), np.concatenate(owner)


def nn(a, b):
    from scipy.spatial import cKDTree
    return cKDTree(b).query(a)[0]


def occupancy(P, origin):
    return set(map(tuple, np.floor((P - origin) / CELL_M).astype(np.int64)))


def score(traj_dir, truth_dir, registry, scans_path, calibration=DEFAULT_CAL, out=None, tolerance_ms=250.0,
          scan_step=2, rmin=0.30, rmax=6.0):
    out = Path(out or Path(traj_dir) / "map2d"); out.mkdir(parents=True, exist_ok=True)
    t, P, Q, meta = tum.read(Path(traj_dir))
    robot, frame = meta["robot"], meta["frame"]
    reg = json.loads(Path(registry).read_text())
    arms = reg["robots"][robot]["lever_arm_from_pivot_m"]
    cal = json.loads(Path(calibration).read_text())["robots"].get(robot, {})
    if cal.get("status") != "ok":
        result = {"robot": robot, "algorithm": meta["algorithm"], "status": "blocked",
                  "reason": f"no MoCap lidar calibration for {robot} in {Path(calibration).name}"}
        (out / "map2d.json").write_text(json.dumps(result, indent=1) + "\n"); return result
    mount = np.asarray(reg["cad_base_to_sensor"]["laser"]["xyz"][:2], float)
    tol = int(tolerance_ms * 1e6)

    exy, eyaw, _ = E.planarise(t, P, Q, meta)
    exy, eyaw = to_base(exy, eyaw, arms[frame], arms["base"])
    tg, gxy, gyaw = E.load_truth(Path(truth_dir), robot)
    gxy, gyaw = to_base(gxy, gyaw, [0.0, 0.0], arms["base"])
    t0, t1 = E.window(Path(truth_dir))
    invalid = E.outages(Path(truth_dir), robot)

    # SE(2) alignment on a 10 Hz grid over the window (base point)
    grid = np.arange(t0, t1, 100_000_000, dtype=np.int64)
    gi, gok = E.associate(grid, tg, tol); ei, eok = E.associate(grid, t, tol)
    bad = np.zeros(len(grid), bool)
    for lo, hi in invalid:
        bad |= (grid >= lo) & (grid < hi)
    m = gok & eok & ~bad
    if m.sum() < 10:
        result = {"robot": robot, "algorithm": meta["algorithm"], "status": "failed", "reason": "too few matched poses"}
        (out / "map2d.json").write_text(json.dumps(result, indent=1) + "\n"); return result
    _, Rm, tv = E.umeyama2(exy[ei[m]], gxy[gi[m]], False)
    ra = np.arctan2(Rm[1, 0], Rm[0, 0])
    axy, ayaw = exy @ Rm.T + tv, eyaw + ra
    base_ate = float(np.sqrt(np.mean(np.sum((axy[ei[m]] - gxy[gi[m]]) ** 2, 1))))

    scans = dict(np.load(scans_path))
    st = scans["t_ns"].astype(np.int64)
    idx = np.arange(0, len(st), scan_step)
    idx = idx[(st[idx] >= t0) & (st[idx] <= t1)]
    for lo, hi in invalid:
        idx = idx[~((st[idx] >= lo) & (st[idx] < hi))]
    gp, ga = interp_pose(st[idx], tg, gxy, gyaw, 50_000_000)
    ep, ea = interp_pose(st[idx], t, axy, ayaw, tol)
    keep_ref = ~np.isnan(ga)
    both = keep_ref & ~np.isnan(ea)
    if both.sum() < 10:
        result = {"robot": robot, "algorithm": meta["algorithm"], "status": "failed", "reason": "too few scans with both poses"}
        (out / "map2d.json").write_text(json.dumps(result, indent=1) + "\n"); return result
    args = (cal["heading_rad"], cal["mirror"], mount, rmin, rmax)
    R_all, _ = place(scans, idx[keep_ref], gp[keep_ref], ga[keep_ref], *args)   # full reference map
    Rb, _ = place(scans, idx[both], gp[both], ga[both], *args)                  # reference, scans with an estimate
    Eb, _ = place(scans, idx[both], ep[both], ea[both], *args)                  # estimate, same returns
    pe = np.linalg.norm(Eb - Rb, axis=1)
    dyaw = np.degrees(np.angle(np.exp(1j * (ea[both] - ga[both]))))   # estimate minus MoCap heading, after alignment
    acc = nn(Eb, R_all); comp = nn(R_all, Eb)
    origin = np.floor(R_all.min(0) / CELL_M) * CELL_M - 1.0
    oe, orf = occupancy(Eb, origin), occupancy(R_all, origin)
    result = {
        "robot": robot, "algorithm": meta["algorithm"], "frame": frame, "status": "ok",
        "window_epoch_s": [t0 / 1e9, t1 / 1e9], "tolerance_ms": tolerance_ms,
        "scans": {"in_window": int(len(idx)), "reference": int(keep_ref.sum()), "with_estimate": int(both.sum()),
                  "scan_coverage": float(both.sum() / max(keep_ref.sum(), 1)), "step": scan_step},
        "returns": {"reference": int(len(R_all)), "estimate": int(len(Eb)), "range_m": [rmin, rmax]},
        "alignment": {"se2_rotation_deg": float(np.degrees(ra)), "base_point_ate_m": base_ate},
        "point_error_m": {"rmse": float(np.sqrt(np.mean(pe ** 2))), "median": float(np.median(pe)),
                          "p90": float(np.percentile(pe, 90))},
        "heading_error_deg": {"median": float(np.median(dyaw)), "rmse": float(np.sqrt(np.mean(dyaw ** 2))),
                              "p90_abs": float(np.percentile(np.abs(dyaw), 90))},
        "accuracy": {"median_m": float(np.median(acc)), "within_5cm": float(np.mean(acc < 0.05)),
                     "within_10cm": float(np.mean(acc < 0.10))},
        "completeness": {"within_5cm": float(np.mean(comp < 0.05)), "within_10cm": float(np.mean(comp < 0.10))},
        "occupancy_iou_5cm": float(len(oe & orf) / max(len(oe | orf), 1)),
        "lidar": {"heading_deg": cal["heading_deg"], "mirror": cal["mirror"], "mount_xy_m": mount.tolist(),
                  "calibration": Path(calibration).name},
    }
    (out / "map2d.json").write_text(json.dumps(result, indent=1) + "\n")
    try:
        import matplotlib; matplotlib.use("Agg"); import matplotlib.pyplot as plt
        fig, ax = plt.subplots(figsize=(7, 6.5))
        ax.scatter(R_all[::2, 0], R_all[::2, 1], s=0.3, c="#9aa3ab", label="lidar at MoCap poses (reference)")
        ax.scatter(Eb[::2, 0], Eb[::2, 1], s=0.3, c="#d1495b", alpha=0.5, label=f"lidar at {meta['algorithm']} poses")
        ax.set_aspect("equal"); ax.grid(color="#eee")
        lo, hi = np.percentile(R_all, [0.5, 99.5], axis=0); ax.set_xlim(lo[0] - .3, hi[0] + .3); ax.set_ylim(lo[1] - .3, hi[1] + .3)
        ax.legend(loc="upper right", fontsize=7, markerscale=10)
        ax.set_title(f"{robot} {meta['algorithm']}: point error RMSE {result['point_error_m']['rmse']:.3f} m, "
                     f"accuracy {result['accuracy']['within_5cm']:.0%} / completeness {result['completeness']['within_5cm']:.0%} within 5 cm",
                     fontsize=8, loc="left")
        fig.tight_layout(); fig.savefig(out / "map2d.png", dpi=130); plt.close(fig)
    except ImportError:
        pass
    return result


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("traj", type=Path); ap.add_argument("truth", type=Path); ap.add_argument("registry", type=Path)
    ap.add_argument("scans", type=Path)
    ap.add_argument("--calibration", type=Path, default=DEFAULT_CAL)
    ap.add_argument("--out", type=Path)
    ap.add_argument("--tolerance-ms", type=float, default=250.0)
    a = ap.parse_args(argv)
    r = score(a.traj, a.truth, a.registry, a.scans, a.calibration, a.out, a.tolerance_ms)
    print(json.dumps({k: r.get(k) for k in ("robot", "algorithm", "status", "point_error_m", "accuracy", "completeness",
                                            "occupancy_iou_5cm")}, indent=1))
    return r


if __name__ == "__main__":
    main()
