"""lidar.py: 2D lidar scan matching between robots, as measurement factors for collaborative back ends (GBP).

Sensor data only (robot /scan + the robot's own front-end trajectory); MoCap / ground truth is never read.

  scans.npz (cached in <out>/inputs/<robot>/): t_ns (scan mid-time, host clock: header stamp + scan_time / 2),
      ranges (n x beams, float32, NaN = no return), angle_min, angle_increment, range_min, range_max.
  self mask returns closer than self_radius_m are dropped: the robot's own chassis sits in the scan (S4: every robot,
            beams within ~+-48 deg of the lidar's zero direction, constant 0.10-0.23 m, ~15 % of all returns) and,
            being fixed in the lidar frame, would pull scan matching towards "no motion". self_hits() reports it.
  mount     lidar -> front-end planar sensor frame. Translation from CAD (registry cad_base_to_sensor: laser minus
            camera, base frame). Heading (and a possible mirrored beam order) measured per robot by 2D hand-eye
            calibration: ICP between scans ~0.5 s apart gives the lidar's own motion B, the front end gives A, and
            A X = X B is solved for the rotation of X with its translation fixed. Gross angular ICP outliers are
            rejected by a median/MAD consensus before the rotation RMS gate is applied. Nothing is assumed from /tf.
  matching  robot A keyframe vs robot B keyframe taken at (nearly) the same time; each side is a short submap
            (scans within +-submap_s, moved into the keyframe frame along that robot's own front end). Global search:
            for every rotation step, FFT cross-correlation of A's rasterised points with B's Gaussian likelihood
            grid, then point-to-point ICP refinement. Accepted only if
              * ICP inlier fraction >= min_inlier_frac and inlier RMSE <= max_rmse_m, and
              * unambiguous: the top n_hypotheses distinct correlation peaks are each refined by ICP; the winner's
                inlier fraction must beat the best distinct rival by >= min_frac_margin (a rectangular room matches
                180 degrees out almost as well; only furniture/clutter breaks the tie).
  loops     OPTIONAL, separate: loop closures within one robot. Candidates from the robot's own front end only:
            keyframes >= loop_min_gap_s apart whose front-end positions are within loop_radius_m. Same match() and
            gates, plus a drift gate: the match may differ from the front-end prediction by at most
            loop_max_dev_m + loop_dev_per_m x d and loop_max_dev_deg + loop_dev_deg_per_m x d, where d is the
            front-end path length between the two keyframes (odometry drift grows with distance travelled, so a fixed
            bound rejects the true loops of exactly the robots that drift most; a wrong match is metres or ~180 deg
            off and is also caught by the ambiguity and consistency gates).
  consistency  per robot pair, each accepted match implies where B's front-end map sits in A's; only the largest
            mutually consistent set (within consist_m / consist_deg, a pairwise-consistency check in the spirit of
            PCM, Mangelson et al. 2018) is kept, and only if it has >= min_consistent matches.
"""
import json
import math
from pathlib import Path

import numpy as np
from scipy.ndimage import gaussian_filter
from scipy.spatial import cKDTree

SCAN = "/scan"
DEFAULTS = dict(self_radius_m=0.30, min_calib_pairs=50, max_calib_rot_rms_deg=1.2, kf_stride=4, max_dt_ms=150, submap_s=1.0, submap_every=3, max_range_m=8.0, res_m=0.05,
                grid_m=24.0, blur_m=0.08, angle_step_deg=2.0, min_inlier_frac=0.6, inlier_m=0.10, max_rmse_m=0.06,
                min_frac_margin=0.10, n_hypotheses=4, amb_dist_m=0.5, amb_angle_deg=20.0, consist_m=0.4, consist_deg=8.0,
                min_consistent=3, sigma_m=0.05, sigma_rad=0.02, loop_stride=3, loop_min_gap_s=30.0, loop_radius_m=0.5,
                loop_max_dev_m=0.6, loop_max_dev_deg=15.0, loop_dev_per_m=0.05, loop_dev_deg_per_m=1.0,
                calib_dt_s=0.5, calib_every_s=2.0, calib_rot_outlier_floor_deg=3.0, calib_rot_outlier_sigma=3.0)


def rot(t):
    c, s = math.cos(t), math.sin(t)
    return np.array([[c, -s], [s, c]])


def compose(a, b):
    return np.array([*(a[:2] + rot(a[2]) @ b[:2]), a[2] + b[2]])


def inverse(a):
    return np.array([*(-rot(a[2]).T @ a[:2]), -a[2]])


def relative(a, b):
    return compose(inverse(a), b)


def wrap(a):
    return (a + math.pi) % (2 * math.pi) - math.pi


def calibration_rotation_inliers(rot_a, rot_b, cfg):
    """Reject gross angular ICP outliers without hiding a systematic rotation bias."""
    residual = np.arctan2(np.sin(np.asarray(rot_b) - np.asarray(rot_a)),
                          np.cos(np.asarray(rot_b) - np.asarray(rot_a)))
    center = float(np.median(residual))
    deviation = np.abs(np.arctan2(np.sin(residual - center), np.cos(residual - center)))
    mad = float(np.median(deviation))
    threshold = max(math.radians(cfg["calib_rot_outlier_floor_deg"]),
                    cfg["calib_rot_outlier_sigma"] * 1.4826 * mad)
    return deviation <= threshold, center, threshold


# ---------------------------------------------------------------- extraction
def extract(bag, inputs_dir):
    """Cache /scan of one robot bag as scans.npz in inputs_dir; returns the loaded arrays."""
    d = Path(inputs_dir); f = d / "scans.npz"
    if f.is_file():
        return dict(np.load(f))
    from mcap.reader import make_reader
    from mcap_ros2.decoder import DecoderFactory
    dec = DecoderFactory(); t, rng, meta = [], [], None
    with open(bag, "rb") as fh:
        for sch, ch, m in make_reader(fh).iter_messages(topics=[SCAN]):
            msg = dec.decoder_for(ch.message_encoding, sch)(m.data)
            r = np.asarray(msg.ranges, np.float32)
            r[~np.isfinite(r) | (r < msg.range_min) | (r > msg.range_max)] = np.nan
            if meta is None:
                meta = (msg.angle_min, msg.angle_increment, msg.range_min, msg.range_max, len(r))
            if len(r) != meta[4]:
                continue
            t.append(msg.header.stamp.sec * 10**9 + msg.header.stamp.nanosec + int(msg.scan_time * 0.5e9))
            rng.append(r)
    if meta is None:
        raise RuntimeError(f"{bag}: no {SCAN} messages")
    out = dict(t_ns=np.asarray(t, np.int64), ranges=np.stack(rng), angle_min=np.float64(meta[0]),
               angle_increment=np.float64(meta[1]), range_min=np.float64(meta[2]), range_max=np.float64(meta[3]))
    np.savez_compressed(f, **out)
    return out


def self_hits(scans, radius=0.4, frac=0.5):
    """Beams that return a short (< radius), near-constant range in more than frac of all scans: the robot itself."""
    R = scans["ranges"]; a = np.degrees(scans["angle_min"] + scans["angle_increment"] * np.arange(R.shape[1]))
    short = np.where(R < radius, R, np.nan)
    k = np.where((R < radius).mean(0) > frac)[0]
    return {"beams": len(k), "angles_deg": [round(float(a[i]), 1) for i in k],
            "max_range_m": float(np.nanmax(np.nanmedian(short[:, k], 0))) if len(k) else None,   # per-beam median:
            # the body is a constant return; occasional nearer/farther real objects on those beams are not it
            "returns_within_0.3m_frac": float(np.nanmean(R < 0.3))}


def points(scans, i, max_range, mirror=False, min_range=0.0):
    r = scans["ranges"][i].astype(float)
    a = scans["angle_min"] + scans["angle_increment"] * np.arange(len(r))
    ok = np.isfinite(r) & (r <= max_range) & (r >= min_range)
    a, r = a[ok], r[ok]
    if mirror:
        a = -a
    return np.column_stack([r * np.cos(a), r * np.sin(a)])


def transform(P, T):
    return P @ rot(T[2]).T + T[:2]


# ---------------------------------------------------------------- registration
def icp(src, dst, init, iters=30, inlier_m=0.10):
    """Point-to-point 2D ICP: T such that transform(src, T) ~ dst. Returns T, inlier fraction, inlier RMSE."""
    tree = cKDTree(dst); T = np.array(init, float)
    for k in range(iters):
        thr = max(inlier_m, 0.5 * (1 - k / iters))
        p = transform(src, T)
        d, j = tree.query(p)
        m = d < thr
        if m.sum() < 10:
            return T, 0.0, float("inf")
        a, b = src[m], dst[j[m]]
        ma, mb = a.mean(0), b.mean(0)
        H = (a - ma).T @ (b - mb)
        th = math.atan2(H[0, 1] - H[1, 0], H[0, 0] + H[1, 1])
        t = mb - rot(th) @ ma
        new = np.array([t[0], t[1], th])
        if np.abs(new - T).max() < 1e-5:
            T = new; break
        T = new
    d, _ = tree.query(transform(src, T))
    m = d < inlier_m
    return T, float(m.mean()), float(np.sqrt(np.mean(d[m] ** 2))) if m.any() else float("inf")


class Grid:
    """Gaussian likelihood field of a reference point set, centred on the origin."""

    def __init__(self, ref, cfg):
        self.res = cfg["res_m"]; self.n = int(round(cfg["grid_m"] / self.res)); self.c = self.n // 2
        occ = np.zeros((self.n, self.n))
        ij = np.round(ref / self.res).astype(int) + self.c
        ok = (ij >= 0).all(1) & (ij < self.n).all(1)
        occ[ij[ok, 0], ij[ok, 1]] = 1.0
        L = gaussian_filter(occ, cfg["blur_m"] / self.res)
        self.L = L / max(L.max(), 1e-12)
        self.F = np.fft.rfft2(self.L)

    def search(self, src, cfg):
        """Best (x, y, theta) placing src on the field, the correlation peak per rotation, normalised by |src|."""
        best = []
        for th in np.deg2rad(np.arange(0.0, 360.0, cfg["angle_step_deg"])):
            p = src @ rot(th).T
            ij = np.round(p / self.res).astype(int) + self.c
            ok = (ij >= 0).all(1) & (ij < self.n).all(1)
            S = np.zeros((self.n, self.n)); np.add.at(S, (ij[ok, 0], ij[ok, 1]), 1.0)
            C = np.fft.irfft2(self.F * np.conj(np.fft.rfft2(S)), s=S.shape)   # C[s] = sum_x L[x + s] S[x]
            k = int(np.argmax(C)); u, v = np.unravel_index(k, C.shape)
            u = u - self.n if u > self.n // 2 else u; v = v - self.n if v > self.n // 2 else v
            best.append((float(C.flat[k]) / max(len(src), 1), u * self.res, v * self.res, th))
        return best


def match(src, ref, cfg):
    """Global match of src (A submap, A keyframe frame) onto ref (B submap, B keyframe frame).
    The best correlation peak and up to n_hypotheses - 1 distinct alternatives (>= amb_dist_m or amb_angle_deg apart)
    are each refined by ICP; the hypothesis with the most inliers wins. Ambiguity gate: its inlier fraction must beat
    the best distinct alternative by min_frac_margin (in a bare rectangle the 180-degree twin fits equally well).
    Returns dict with T (A keyframe in B keyframe frame), quality numbers and accepted flag."""
    peaks = Grid(ref, cfg).search(src, cfg)
    peaks.sort(key=lambda p: -p[0])
    hyp = []
    for p in peaks:
        if all(abs(wrap(p[3] - h[3])) >= math.radians(cfg["amb_angle_deg"]) or
               math.hypot(p[1] - h[1], p[2] - h[2]) >= cfg["amb_dist_m"] for h in hyp):
            hyp.append(p)
        if len(hyp) >= cfg["n_hypotheses"]:
            break
    ref_h = []
    for p in hyp:
        T, frac, rmse = icp(src, ref, [p[1], p[2], p[3]], inlier_m=cfg["inlier_m"])
        ref_h.append((frac, -rmse, T, rmse, p[0]))
    ref_h.sort(key=lambda h: (h[0], h[1]), reverse=True)
    frac, _, T, rmse, score = ref_h[0]
    # alternatives that ICP pulled onto the winner are the same solution, not rivals
    rivals = [h for h in ref_h[1:] if abs(wrap(h[2][2] - T[2])) >= math.radians(cfg["amb_angle_deg"]) or
              math.hypot(*(h[2][:2] - T[:2])) >= cfg["amb_dist_m"]]
    alt = rivals[0][0] if rivals else 0.0
    margin = frac - alt
    ok = frac >= cfg["min_inlier_frac"] and rmse <= cfg["max_rmse_m"] and margin >= cfg["min_frac_margin"]
    return {"T": T, "score": score, "inlier_frac": frac, "alt_inlier_frac": alt, "frac_margin": margin,
            "rmse_m": rmse, "accepted": bool(ok)}


# ---------------------------------------------------------------- per-robot helpers
class LidarRobot:
    """Scans of one robot tied to its front-end trajectory (pipeline.fleet.gbp.Robot: t, pose, kf)."""

    def __init__(self, robot, scans, mount_xy, cfg):
        self.r, self.s, self.cfg = robot, scans, cfg
        self.mount = np.array([mount_xy[0], mount_xy[1], 0.0]); self.mirror = False
        self.tol = int(cfg["max_dt_ms"] * 1e6)

    def fe_index(self, t_ns):
        t = self.r.t
        i = int(np.clip(np.searchsorted(t, t_ns), 1, len(t) - 1))
        j = i - 1 if abs(t[i - 1] - t_ns) <= abs(t[i] - t_ns) else i
        return j if abs(t[j] - t_ns) <= self.tol else None

    def scan_index(self, t_ns):
        t = self.s["t_ns"]
        i = int(np.clip(np.searchsorted(t, t_ns), 1, len(t) - 1))
        j = i - 1 if abs(t[i - 1] - t_ns) <= abs(t[i] - t_ns) else i
        return j if abs(t[j] - t_ns) <= self.tol else None

    def calibrate(self):
        """Hand-eye: lidar heading (and beam order) in the front-end planar frame, translation fixed from CAD."""
        cfg, s = self.cfg, self.s
        out = {}
        for mirror in (False, True):
            U, V, rotB, rotA = [], [], [], []
            t0, t1 = s["t_ns"][0], s["t_ns"][-1]
            for tc in np.arange(t0, t1 - cfg["calib_dt_s"] * 1e9, cfg["calib_every_s"] * 1e9):
                i = self.scan_index(int(tc)); j = self.scan_index(int(tc + cfg["calib_dt_s"] * 1e9))
                if i is None or j is None:
                    continue
                fi, fj = self.fe_index(int(s["t_ns"][i])), self.fe_index(int(s["t_ns"][j]))
                if fi is None or fj is None:
                    continue
                A = relative(self.r.pose[fi], self.r.pose[fj])
                if math.hypot(A[0], A[1]) < 0.03 and abs(A[2]) < math.radians(3):
                    continue
                pi = points(s, i, cfg["max_range_m"], mirror, cfg["self_radius_m"]); pj = points(s, j, cfg["max_range_m"], mirror, cfg["self_radius_m"])
                if len(pi) < 40 or len(pj) < 40:
                    continue
                B, frac, rmse = icp(pj, pi, [0, 0, A[2]])
                if frac < 0.7:
                    continue
                tX = self.mount[:2]
                U.append(B[:2]); V.append(A[:2] + (rot(A[2]) - np.eye(2)) @ tX)
                rotB.append(B[2]); rotA.append(A[2])
            if len(U) < 10:
                out[mirror] = None; continue
            U, V = np.array(U), np.array(V)
            rotA, rotB = np.asarray(rotA), np.asarray(rotB)
            keep, rot_center, rot_threshold = calibration_rotation_inliers(rotA, rotB, cfg)
            if keep.sum() < 10:
                out[mirror] = None; continue
            U, V, rotA, rotB = U[keep], V[keep], rotA[keep], rotB[keep]
            H = U.T @ V
            phi = math.atan2(H[0, 1] - H[1, 0], H[0, 0] + H[1, 1])
            res = V - U @ rot(phi).T
            rot_residual = np.arctan2(np.sin(rotB - rotA), np.cos(rotB - rotA))
            n_rej = int(len(keep) - keep.sum())
            out[mirror] = {"phi_rad": phi, "pairs": len(U), "pairs_before_outlier_rejection": int(len(keep)),
                           # truncated least squares over every pair: a rejected pair costs the threshold, so a
                           # hypothesis cannot win by discarding its worst pairs (S4 agv105 picked the mirrored
                           # beam order on inlier RMS alone: 0.49 deg with 16 rejected vs 0.55 deg with 5)
                           "rot_tls_rms_rad": float(np.sqrt((np.sum(rot_residual ** 2) + n_rej * rot_threshold ** 2)
                                                            / len(keep))),
                           "rejected_rotation_outliers": int(len(keep) - keep.sum()),
                           "rotation_outlier_threshold_deg": math.degrees(rot_threshold),
                           "rotation_residual_median_deg": math.degrees(rot_center),
                           "rot_rms_rad": float(np.sqrt(np.mean(rot_residual ** 2))),
                           "trans_rms_m": float(np.sqrt(np.mean(np.sum(res ** 2, 1))))}
        cands = [(k, v) for k, v in out.items() if v]
        if not cands:   # e.g. a lidar with too few valid returns: excluded from matching, reported, not fatal
            return {"mirror": None, "phi_rad": float("nan"), "pairs": 0, "rot_rms_rad": float("nan"),
                    "trans_rms_m": float("nan"), "mount_xy_m": self.mount[:2].tolist(),
                    "alternatives": {str(k): v for k, v in out.items()}, "failed": "fewer than 10 usable scan pairs"}
        mirror, best = min(cands, key=lambda kv: kv[1]["rot_tls_rms_rad"] + kv[1]["trans_rms_m"])
        self.mirror = mirror; self.mount[2] = best["phi_rad"]
        return {"mirror": mirror, **best, "mount_xy_m": self.mount[:2].tolist(),
                "alternatives": {str(k): v for k, v in out.items()}}

    def submap(self, k):
        """Points of the scans within +-submap_s of keyframe k, in that keyframe's planar sensor frame."""
        cfg, s = self.cfg, self.s
        tk = self.r.t[self.r.kf[k]]; kp = self.r.pose[self.r.kf[k]]
        lo = np.searchsorted(s["t_ns"], tk - cfg["submap_s"] * 1e9); hi = np.searchsorted(s["t_ns"], tk + cfg["submap_s"] * 1e9)
        pts = []
        for i in range(lo, hi, cfg["submap_every"]):
            fi = self.fe_index(int(s["t_ns"][i]))
            if fi is None:
                continue
            Tk_i = relative(kp, self.r.pose[fi])
            pts.append(transform(transform(points(s, i, cfg["max_range_m"], self.mirror, cfg["self_radius_m"]), self.mount), Tk_i))
        return np.vstack(pts) if pts else np.zeros((0, 2))


def factors(robots, scans, mounts, cfg, inter=True, loops=False, log=print, fixed=None):
    """robots: {name: gbp.Robot}; scans: {name: scans dict}; mounts: {name: (x, y)} lidar position in the front-end
    planar frame. fixed: {name: {phi_rad, mirror, source}} lidar heading in the front-end frame from an independent
    calibration; robots not in it are hand-eye calibrated against their own front end (LidarRobot.calibrate).
    Returns (inter-robot factors, intra-robot loop factors, report); each factor (a, ka, b, kb, z) with
    z = B keyframe pose in A keyframe frame (b == a for loops)."""
    fixed = fixed or {}
    cfg = {**DEFAULTS, **(cfg or {})}
    L = {n: LidarRobot(robots[n], scans[n], mounts[n], cfg) for n in robots}
    report = {"calibration": {}, "pairs": {}, "settings": cfg}
    for n, lr in L.items():
        report.setdefault("self_hits", {})[n] = sh = self_hits(scans[n])
        if sh["max_range_m"] is not None and sh["max_range_m"] >= cfg["self_radius_m"]:
            raise RuntimeError(f"{n}: self-hit returns reach {sh['max_range_m']:.2f} m, beyond self_radius_m")
        if n in fixed:
            f = fixed[n]; lr.mirror = bool(f["mirror"]); lr.mount[2] = f["phi_rad"]
            report["calibration"][n] = c = {"mirror": lr.mirror, "phi_rad": float(f["phi_rad"]), "pairs": 0,
                                            "rot_rms_rad": float("nan"), "trans_rms_m": float("nan"),
                                            "mount_xy_m": lr.mount[:2].tolist(), "source": f["source"], "usable": True}
        else:
            report["calibration"][n] = lr.calibrate()
            c = report["calibration"][n]
            c["source"] = "this run's hand-eye fit against its own front end"
            c["usable"] = bool(c["pairs"] >= cfg["min_calib_pairs"] and math.degrees(c["rot_rms_rad"]) <= cfg["max_calib_rot_rms_deg"])
        c["valid_return_frac"] = float(np.isfinite(scans[n]["ranges"]).mean())
        log(f"[lidar] {n}: heading {math.degrees(c['phi_rad']):.1f} deg, mirror {c['mirror']}, "
            f"rot rms {math.degrees(c['rot_rms_rad']):.2f} deg, trans rms {c['trans_rms_m'] * 100:.1f} cm ({c['pairs']} pairs); "
            f"{c['source']}")
    names = [n for n in robots if report["calibration"][n]["usable"]]; factors = []
    report["excluded"] = [n for n in robots if n not in names]
    if report["excluded"]:
        log(f"[lidar] excluded (calibration below min_calib_pairs / max_calib_rot_rms_deg): {report['excluded']}")
    sub_cache = {}

    def sub(n, k):
        if (n, k) not in sub_cache:
            sub_cache[(n, k)] = L[n].submap(k)
        return sub_cache[(n, k)]

    loop_f = []
    report["loops"] = {}
    for r in (names if loops else []):
        rb = robots[r]; P = rb.pose[rb.kf]; T = rb.t[rb.kf] / 1e9
        S = np.concatenate([[0.0], np.cumsum(np.hypot(*np.diff(P[:, :2], axis=0).T))])   # path length at each keyframe
        tried = acc = 0; rej_dev = 0; done = set()
        for ka in range(0, len(rb.kf), cfg["loop_stride"]):
            far = T - T[ka] >= cfg["loop_min_gap_s"]            # later visits only: each pair once
            if not far.any():
                continue
            d = np.where(far, np.hypot(*(P[:, :2] - P[ka, :2]).T), np.inf)
            kb = int(np.argmin(d))
            if d[kb] > cfg["loop_radius_m"] or (ka // cfg["loop_stride"], kb // cfg["loop_stride"]) in done:
                continue
            done.add((ka // cfg["loop_stride"], kb // cfg["loop_stride"]))
            A, B = sub(r, ka), sub(r, kb)
            if len(A) < 60 or len(B) < 60:
                continue
            tried += 1
            m = match(A, B, cfg)
            if not m["accepted"]:
                continue
            z = inverse(m["T"])                                  # kb in ka frame
            pred = relative(P[ka], P[kb])
            dist = abs(S[kb] - S[ka])
            if (math.hypot(*(z[:2] - pred[:2])) > cfg["loop_max_dev_m"] + cfg["loop_dev_per_m"] * dist or
                    math.degrees(abs(wrap(z[2] - pred[2]))) > cfg["loop_max_dev_deg"] + cfg["loop_dev_deg_per_m"] * dist):
                rej_dev += 1; continue
            acc += 1; loop_f.append((r, ka, r, kb, z))
        report["loops"][r] = {"tried": tried, "accepted": acc, "rejected_by_drift_gate": rej_dev}
        log(f"[lidar] {r} loops: {tried} tried, {acc} accepted, {rej_dev} rejected by drift gate")

    for ia, a in enumerate(names if inter else []):
        for b in names[ia + 1:]:
            ra, rb = robots[a], robots[b]
            cand, tried = [], 0
            for ka in range(0, len(ra.kf), cfg["kf_stride"]):
                ta = ra.t[ra.kf[ka]]
                kb = int(np.argmin(np.abs(rb.t[rb.kf] - ta)))
                if abs(rb.t[rb.kf[kb]] - ta) > cfg["max_dt_ms"] * 1e6 * 5:
                    continue
                A, B = sub(a, ka), sub(b, kb)
                if len(A) < 60 or len(B) < 60:
                    continue
                tried += 1
                m = match(A, B, cfg)                     # A keyframe in B keyframe frame
                if m["accepted"]:
                    z = inverse(m["T"])                  # B keyframe in A keyframe frame
                    # where B's front-end map sits in A's front-end map
                    off = compose(compose(ra.pose[ra.kf[ka]], z), inverse(rb.pose[rb.kf[kb]]))
                    cand.append((ka, kb, z, off, m))
            keep = []
            for c in cand:
                s = [d for d in cand if math.hypot(*(d[3][:2] - c[3][:2])) <= cfg["consist_m"]
                     and abs(wrap(d[3][2] - c[3][2])) <= math.radians(cfg["consist_deg"])]
                if len(s) > len(keep):
                    keep = s
            used = keep if len(keep) >= cfg["min_consistent"] else []
            factors += [(a, ka, b, kb, z) for ka, kb, z, _, _ in used]
            report["pairs"][f"{a}-{b}"] = {"tried": tried, "accepted_matches": len(cand), "consistent": len(keep),
                                           "used": len(used)}
            log(f"[lidar] {a}-{b}: {tried} tried, {len(cand)} matches accepted, largest consistent set {len(keep)}, used {len(used)}")
    return factors, loop_f, report
