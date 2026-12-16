#!/usr/bin/env python3
"""voxel3d.py: merged 3D occupancy (voxel) map of a team from the D455 depth images, at a method's poses, scored
against the same map at MoCap poses. The 3D counterpart of pipeline.occgrid.

  python3 -m pipeline.voxel3d <method_dir> <inputs_dir> <truth_dir> [--robots agv100,agv101] [--align team|robot]
                              [--registry robots.json] [--out <dir>] [--frame-step 5] [--pixel-step 4]

<method_dir> holds <robot>/trajectory.{tum,json}; <inputs_dir> holds <robot>/rgbd (pipeline.inputs export: depth
registered to the rectified colour camera, intrinsics in calibration.txt, host-clock stamps in pairs_host.txt).
Every robot's depth images are ray-cast into ONE log-odds voxel grid at the method's poses; the reference grid casts
exactly the same frames at MoCap poses, so the two maps differ only through the poses. MoCap is used only for scoring
and for the alignment.

Steps:
 1-2. poses and alignment: exactly as pipeline.occgrid (occgrid.team_poses): planar base poses, one SE(2) for the
    team (--align team) or per robot (--align robot). The robots drive on a flat floor, so the camera pose is the planar
    base pose (x, y, yaw; z = 0, roll = pitch = 0) composed with the camera mount.
 3. camera mount: base_footprint -> camera_link from robots.json cad_base_to_sensor.camera_link (CAD/assembly,
    hand-mounted, upside down), camera_link -> colour optical frame with the RealSense factory depth -> colour offset
    recorded in rgbd/export.json, then rotated about the vertical by the robot's measured camera heading
    (cfg camera_yaw "mocap_session": pipeline.lidar_cal.camera_yaw, per MoCap session, leave-this-run-out; robots
    without a value keep the CAD heading and are flagged). The floor seen in the reference map is reported
    (floor_check) as a check on the mount's height and tilt.
 4. frames: every frame_step-th RGB-D pair (host clock) inside the evaluation window, outside MoCap outages, with
    both an estimated pose (within tolerance) and a MoCap pose (within 50 ms). The same frames build both maps.
 5. ray casting: every pixel_step-th pixel with depth in [rmin, rmax]; voxels along the ray (sampled at half a voxel)
    are free, the end voxel is occupied unless it is floor (z < z_floor) or above z_max; depth beyond rmax makes the
    ray free up to rmax with no hit. A voxel counts once per frame and occupied wins. Log-odds and thresholds as
    occgrid.
 6. metrics: occgrid.compare on the voxel arrays: occupied IoU, occupied precision/recall within 5 cm and 10 cm
    (3D distance transform), conflict rate, known-voxel agreement, known volume.
 Writes voxel3d.json, voxel3d.png (top views), and estimate.ply / reference.ply (occupied voxel centres) in --out.
"""
import argparse
import json
import math
import sys
from pathlib import Path

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from pipeline import evaluate as E, map2d as M, occgrid as O  # noqa: E402

REGISTRY = O.REGISTRY
DEFAULTS = dict(camera_yaw="mocap_session", res_m=0.05, frame_step=5, pixel_step=4, rmin=0.30, rmax=4.0, z_floor=0.10, z_max=2.5,
                tolerance_ms=250.0, truth_tol_ms=50.0, l_occ=0.85, l_free=-0.40, l_min=-2.0, l_max=3.5,
                p_occ=0.65, p_free=0.35, margin_m=0.3)
R_LINK_OPTICAL = np.array([[0.0, 0.0, 1.0], [-1.0, 0.0, 0.0], [0.0, -1.0, 0.0]])   # optical (x right, y down, z fwd)


def rpy_matrix(roll, pitch, yaw):
    cr, sr, cp, sp, cy, sy = math.cos(roll), math.sin(roll), math.cos(pitch), math.sin(pitch), math.cos(yaw), math.sin(yaw)
    return (np.array([[cy, -sy, 0], [sy, cy, 0], [0, 0, 1]]) @ np.array([[cp, 0, sp], [0, 1, 0], [-sp, 0, cp]])
            @ np.array([[1, 0, 0], [0, cr, -sr], [0, sr, cr]]))


def camera_mount(reg, export, yaw_rad=0.0):
    """(R, t): colour optical frame -> base_footprint. export: rgbd/export.json (depth -> colour translation);
    yaw_rad: measured camera heading in the robot frame (+ left), applied about the vertical axis."""
    link = reg["cad_base_to_sensor"]["camera_link"]
    R_base_link = rpy_matrix(*link["rpy"]); t_base_link = np.asarray(link["xyz"], float)
    t_dc = np.asarray(export.get("depth_to_color_extrinsics", {}).get("translation_m", [0.0, 0.0, 0.0]), float)
    color_in_link = R_LINK_OPTICAL @ (-t_dc)      # p_color = p_depth + t  =>  colour origin at -t in depth optical
    Rz = rpy_matrix(0.0, 0.0, yaw_rad)
    return Rz @ R_base_link @ R_LINK_OPTICAL, t_base_link + R_base_link @ color_in_link


def read_frames(rgbd):
    """[(host_ns, depth_path)] from pairs_host.txt, and intrinsics (fx, fy, cx, cy, w, h)."""
    rgbd = Path(rgbd)
    fx, fy, cx, cy, w, h = map(float, (rgbd / "calibration.txt").read_text().split()[:6])
    frames = []
    for line in (rgbd / "pairs_host.txt").read_text().splitlines():
        if not line.strip():
            continue
        stamp, _, depth = line.split()
        sec, _, frac = stamp.partition(".")
        frames.append((int(sec) * 10**9 + int((frac + "000000000")[:9]), rgbd / depth))
    return frames, (fx, fy, cx, cy, int(w), int(h))


def pixel_rays(K, step):
    """(rows, cols) sampled and unit-depth ray directions (N, 3) in the optical frame."""
    fx, fy, cx, cy, w, h = K
    v, u = np.mgrid[step // 2:h:step, step // 2:w:step]
    d = np.stack([(u - cx) / fx, (v - cy) / fy, np.ones_like(u, float)], -1).reshape(-1, 3)
    return v.reshape(-1), u.reshape(-1), d


class Voxels:
    def __init__(self, lo, hi, cfg):
        self.cfg, self.res = cfg, cfg["res_m"]
        self.origin = np.floor(np.asarray(lo, float) / self.res) * self.res
        self.dims = (np.ceil((np.asarray(hi, float) - self.origin) / self.res).astype(int) + 1)   # nx, ny, nz
        self.L = np.zeros(int(np.prod(self.dims)), np.float32)

    def index(self, P):
        ijk = np.floor((P - self.origin) / self.res).astype(np.int64)
        ok = np.all((ijk >= 0) & (ijk < self.dims), axis=1)
        return (ijk[:, 2] * self.dims[1] + ijk[:, 1]) * self.dims[0] + ijk[:, 0], ok

    def add_frame(self, origin, dirs, rng, hit):
        """origin (3,), dirs (N,3) unit, rng (N,) free length, hit (N,) bool: end point at rng is occupied."""
        if not len(dirs):
            return
        step = self.res / 2
        n = np.maximum((rng / step).astype(int), 1)
        k = np.repeat(np.arange(len(dirs)), n)
        s = (np.arange(n.sum()) - np.repeat(np.cumsum(n) - n, n)) * step
        free, okf = self.index(origin + dirs[k] * s[:, None])
        occ, oko = self.index(origin + dirs[hit] * rng[hit, None])
        occ = np.unique(occ[oko])
        free = np.setdiff1d(np.unique(free[okf]), occ, assume_unique=True)
        self.L[free] += self.cfg["l_free"]; self.L[occ] += self.cfg["l_occ"]
        touched = np.concatenate([free, occ])
        self.L[touched] = np.clip(self.L[touched], self.cfg["l_min"], self.cfg["l_max"])

    def classes(self):
        """(nz, ny, nx) int8: 1 occupied, 0 free, -1 unknown."""
        p = 1 / (1 + np.exp(-self.L))
        c = np.full(self.L.shape, -1, np.int8)
        c[p > self.cfg["p_occ"]] = 1; c[p < self.cfg["p_free"]] = 0
        return c.reshape(self.dims[::-1])

    def centres(self, mask):
        kji = np.argwhere(mask)
        return self.origin + (kji[:, ::-1] + 0.5) * self.res


def frame_points(depth_mm, rows, cols, dirs, cfg):
    """Per sampled pixel: valid, range along the unit ray, hit flag (in camera frame, before floor/height cuts)."""
    z = depth_mm[rows, cols].astype(np.float32) / 1000.0
    valid = z >= cfg["rmin"]
    norm = np.linalg.norm(dirs, axis=1)
    r = z * norm
    hit = valid & (r <= cfg["rmax"])
    rng = np.where(hit, r, cfg["rmax"])
    return valid, rng, hit


def write_ply(path, P, z_max):
    z = np.clip(P[:, 2] / max(z_max, 1e-6), 0, 1)
    rgb = (np.stack([0.15 + 0.8 * z, 0.35 + 0.3 * (1 - abs(2 * z - 1)), 0.95 - 0.8 * z], 1) * 255).astype(np.uint8)
    with open(path, "w") as f:
        f.write(f"ply\nformat ascii 1.0\nelement vertex {len(P)}\nproperty float x\nproperty float y\nproperty float z\n"
                "property uchar red\nproperty uchar green\nproperty uchar blue\nend_header\n")
        for (x, y, zz), (r, g, b) in zip(P, rgb):
            f.write(f"{x:.3f} {y:.3f} {zz:.3f} {r} {g} {b}\n")


def build(method_dir, inputs_dir, truth_dir, robots=None, align="team", registry=REGISTRY, out=None, **over):
    import cv2
    cfg = {**DEFAULTS, **over}
    method_dir, inputs_dir, truth_dir = Path(method_dir), Path(inputs_dir), Path(truth_dir)
    out = Path(out or method_dir / f"voxel3d_{align}"); out.mkdir(parents=True, exist_ok=True)
    reg = json.loads(Path(registry).read_text())
    per, metas, (t0, t1), robots = O.team_poses(method_dir, truth_dir, robots, align, reg, cfg)
    tol = int(cfg["tolerance_ms"] * 1e6)

    placed = {}
    for r in robots:
        p = per[r]
        if "excluded" in p:
            continue
        rgbd = inputs_dir / r / "rgbd"
        if not (rgbd / "pairs_host.txt").is_file():
            p["excluded"] = f"no RGB-D export at {rgbd}"; continue
        export = json.loads((rgbd / "export.json").read_text())
        frames, K = read_frames(rgbd)
        ft = np.array([f[0] for f in frames], np.int64)
        idx = np.arange(0, len(ft), cfg["frame_step"]); idx = idx[(ft[idx] >= t0) & (ft[idx] <= t1)]
        for lo, hi in E.outages(truth_dir, r):
            idx = idx[~((ft[idx] >= lo) & (ft[idx] < hi))]
        gp, ga = M.interp_pose(ft[idx], p["tg"], p["gxy"], p["gyaw"], int(cfg["truth_tol_ms"] * 1e6))
        ep, ea = M.interp_pose(ft[idx], p["t"], p["axy"], p["ayaw"], tol)
        both = ~np.isnan(ga) & ~np.isnan(ea)
        yaw, ysrc = 0.0, "CAD heading (no measured camera heading)"
        if cfg["camera_yaw"] == "mocap_session":
            from pipeline import lidar_cal
            c = lidar_cal.camera_yaw(r, ft[0] / 1e9, ft[-1] / 1e9)
            if c is not None:
                yaw, ysrc = c["phi_rad"], c["source"]
        Rc, tc = camera_mount(reg, export, yaw)
        p["frames"] = {"pairs": len(frames), "in_window": int(len(idx)), "used": int(both.sum()),
                       "step": cfg["frame_step"]}
        p["camera_mount"] = {"R_base_optical": Rc.round(6).tolist(), "t_base_optical_m": tc.round(4).tolist(),
                             "yaw_deg": round(math.degrees(yaw), 3), "yaw_source": ysrc,
                             "source": "robots.json cad_base_to_sensor.camera_link + RealSense depth->colour + yaw"}
        placed[r] = ([frames[i][1] for i in idx[both]], K, (gp[both], ga[both]), (ep[both], ea[both]), Rc, tc)

    if not placed:
        result = {"status": "failed", "reason": "no robot with poses and an RGB-D export", "per_robot": _public(per)}
        (out / "voxel3d.json").write_text(json.dumps(result, indent=1) + "\n"); return result
    ext = np.vstack([np.vstack([g[0], e[0]]) for _, _, g, e, _, _ in placed.values()])
    lo = np.r_[ext.min(0) - cfg["rmax"] - cfg["margin_m"], -0.2]
    hi = np.r_[ext.max(0) + cfg["rmax"] + cfg["margin_m"], cfg["z_max"]]
    V_ref, V_est = Voxels(lo, hi, cfg), Voxels(lo, hi, cfg)
    floor_z = []
    for r, (paths, K, gpose, epose, Rc, tc) in placed.items():
        rows, cols, rays = pixel_rays(K, cfg["pixel_step"])
        unit = rays / np.linalg.norm(rays, axis=1, keepdims=True)
        ub = unit @ Rc.T                                          # ray directions in the base frame
        for k, path in enumerate(paths):
            depth = cv2.imread(str(path), cv2.IMREAD_UNCHANGED)
            if depth is None:
                raise FileNotFoundError(path)
            valid, rng, hit = frame_points(depth, rows, cols, rays, cfg)
            end_z = tc[2] + ub[:, 2] * rng
            hit = hit & (end_z >= cfg["z_floor"]) & (end_z <= cfg["z_max"])
            fl = valid & (rng < 2.0) & (np.abs(end_z) < 0.15) & (ub[:, 2] < -0.05)
            if fl.any():
                floor_z.append(end_z[fl])
            for V, (pp, aa) in ((V_ref, gpose), (V_est, epose)):
                c, s = math.cos(aa[k]), math.sin(aa[k])
                Rw = np.array([[c, -s, 0], [s, c, 0], [0, 0, 1]]); pw = np.r_[pp[k], 0.0]
                V.add_frame(Rw @ tc + pw, ub[valid] @ Rw.T, rng[valid], hit[valid])
    cref, cest = V_ref.classes(), V_est.classes()
    metrics = O.compare(cest, cref, cfg["res_m"])
    fz = np.concatenate(floor_z) if floor_z else np.array([])
    floor_check = {"floor_points": int(len(fz)), "median_z_m": float(np.median(fz)) if len(fz) else None,
                   "iqr_z_m": float(np.subtract(*np.percentile(fz, [75, 25]))) if len(fz) else None,
                   "note": "depth returns within 2 m and |z| < 0.15 m on downward rays, in the base frame with the "
                           "nominal mount; a correct mount puts the floor at z = 0"}
    write_ply(out / "reference.ply", V_ref.centres(cref == 1), cfg["z_max"])
    write_ply(out / "estimate.ply", V_est.centres(cest == 1), cfg["z_max"])
    unmeasured = [r for r in placed if per[r]["camera_mount"]["yaw_deg"] == 0.0]
    result = {"status": "ok", "algorithm": metas[0]["algorithm"], "align": align,
              "camera_yaw_unmeasured": unmeasured,
              "robots_used": list(placed), "robots_excluded": {r: p["excluded"] for r, p in per.items() if "excluded" in p},
              "window_epoch_s": [t0 / 1e9, t1 / 1e9],
              "grid": {"res_m": cfg["res_m"], "origin_xyz_m": V_ref.origin.tolist(), "dims_xyz": [int(v) for v in V_ref.dims]},
              "config": cfg, **metrics, "floor_check": floor_check, "per_robot": _public(per)}
    (out / "voxel3d.json").write_text(json.dumps(result, indent=1) + "\n")
    plot(cref, cest, V_ref, result, out / "voxel3d.png")
    return result


def _public(per):
    keep = ("matched", "ate_m", "frames", "camera_mount", "excluded")
    return {r: {k: v for k, v in p.items() if k in keep} for r, p in per.items()}


def plot(cref, cest, V, result, path):
    try:
        import matplotlib; matplotlib.use("Agg"); import matplotlib.pyplot as plt
    except ImportError:
        return
    z = V.origin[2] + (np.arange(cref.shape[0]) + 0.5) * V.res

    def top(c):
        occ = c == 1
        h = np.where(occ.any(0), z[np.clip(occ.shape[0] - 1 - np.argmax(occ[::-1], 0), 0, None)], np.nan)
        return h
    hr, he = top(cref), top(cest)
    known = (cref >= 0).any(0) | (cest >= 0).any(0)
    rows, cols = np.where(known)
    if not len(rows):
        return
    r0, r1, c0, c1 = rows.min(), rows.max() + 1, cols.min(), cols.max() + 1
    ext = [V.origin[0] + c0 * V.res, V.origin[0] + c1 * V.res, V.origin[1] + r0 * V.res, V.origin[1] + r1 * V.res]
    both = ((cref == 1) & (cest == 1)).sum(0); ro = ((cref == 1) & (cest != 1)).sum(0); eo = ((cest == 1) & (cref != 1)).sum(0)
    diff = np.ones(both.shape + (3,)) * 0.97
    any_ = (both + ro + eo) > 0
    dom = np.argmax(np.stack([both, ro, eo]), 0)
    cols_rgb = np.array([[0.15, 0.15, 0.15], np.array([0x25, 0x7d, 0xe0]) / 255, np.array([0xf4, 0x72, 0x30]) / 255])
    diff[any_] = cols_rgb[dom[any_]]
    fig, ax = plt.subplots(1, 3, figsize=(15, 6.2), layout="constrained")
    for a, h, title in ((ax[0], hr, "reference: depth at MoCap poses"),
                        (ax[1], he, f"estimate: depth at {result['algorithm']} poses ({result['align']} alignment)")):
        a.imshow(np.where(known, 1.0, 0.82)[r0:r1, c0:c1], cmap="gray", vmin=0, vmax=1, origin="lower", extent=ext)
        im = a.imshow(h[r0:r1, c0:c1], cmap="viridis", vmin=0, vmax=result["config"]["z_max"], origin="lower",
                      extent=ext, interpolation="nearest")
        a.set_title(title + "\n(colour = top of occupied voxels, m)", fontsize=9, loc="left")
    fig.colorbar(im, ax=ax[:2], location="bottom", shrink=0.5, label="top of occupied voxels (m)")
    ax[2].imshow(diff[r0:r1, c0:c1], origin="lower", extent=ext, interpolation="nearest")
    pr, rc = result["occupied_precision"]["within_5cm"], result["occupied_recall"]["within_5cm"]
    ax[2].set_title(f"occupied voxels per column: mostly both (dark), reference only (blue), estimate only (orange)\n"
                    f"IoU {result['occupied_iou']:.2f}, precision/recall within 5 cm {pr:.0%}/{rc:.0%}, "
                    f"conflicts {result['conflict_rate']:.1%}", fontsize=9, loc="left")
    for a in ax:
        a.set_aspect("equal"); a.set_xlabel("x (m)")
    ax[0].set_ylabel("y (m)")
    fig.savefig(path, dpi=140); plt.close(fig)


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("method_dir", type=Path); ap.add_argument("inputs_dir", type=Path); ap.add_argument("truth_dir", type=Path)
    ap.add_argument("--robots"); ap.add_argument("--align", choices=("team", "robot"), default="team")
    ap.add_argument("--registry", type=Path, default=REGISTRY)
    ap.add_argument("--out", type=Path)
    ap.add_argument("--frame-step", type=int, default=DEFAULTS["frame_step"])
    ap.add_argument("--pixel-step", type=int, default=DEFAULTS["pixel_step"])
    a = ap.parse_args(argv)
    r = build(a.method_dir, a.inputs_dir, a.truth_dir, a.robots.split(",") if a.robots else None, a.align,
              a.registry, a.out, frame_step=a.frame_step, pixel_step=a.pixel_step)
    print(json.dumps({k: r.get(k) for k in ("status", "algorithm", "align", "robots_used", "robots_excluded",
                                            "occupied_iou", "occupied_precision", "occupied_recall", "conflict_rate",
                                            "known_volume_m3", "floor_check")}, indent=1))
    return r


if __name__ == "__main__":
    main()
