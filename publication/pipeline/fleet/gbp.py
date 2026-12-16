"""GBP collaborative SLAM — standard Gaussian Belief Propagation over a multi-robot planar pose graph.

KIND "fleet". Back end = pipeline.gbp_core (textbook synchronous GBP; see its docstring for references). This adapter
only builds the factor graph from sensor-derived inputs; MoCap / ground truth is never read.

Graph
  variables  keyframe poses of each robot's sensor frame, planar (x, y, theta). Keyframes are taken from the front
             end's trajectory (cfg front_end, default rtabmap_vo) every kf_dist_m / kf_angle_deg / kf_max_dt_s.
  odometry   Between factor for consecutive keyframes of one robot: relative planar motion from the front end;
             noise sigma = a + b * |motion| (cfg odom_sigma_trans: [a, b] metres, odom_sigma_rot: [a, b] radians).
  sightings  PointInFrame factor between robot A's and robot B's keyframes for each robot-tag sighting (ID = robot
             number, cube centre from pipeline.inputs AprilTag poses). The observation is moved from the sighting
             time to A's nearest keyframe along A's own front-end motion; B's cube centre is B's MoCap pivot, i.e.
             minus B's lever arm (registry) in B's sensor frame. A second factor uses the observed face normal to
             constrain relative heading; the four same-ID faces create four 90-degree hypotheses, resolved against
             the initialized relative pose and rejected when the closest hypothesis lacks the configured margin.
             Noise sigma = a + b * range (cfg sight_sigma: [a, b]) and a fixed heading sigma. At most
             max_sightings_per_kf per (A keyframe, B).
  lidar      OPTIONAL (cfg lidar, default true): Between factor between robot A's and robot B's keyframes from 2D scan
             matching of same-time lidar submaps (pipeline.lidar: global correlative search + ICP, ambiguity and
             pairwise-consistency gates). Lidar heading in the front-end frame (cfg lidar_heading): "mocap_session"
             (default) = the MoCap-session lidar heading minus the front end's own heading in the robot frame, both
             leave-this-run-out (pipeline.lidar_cal; calibration/lidar and calibration/camera_yaw), falling back per
             robot to "own_fit" = hand-eye fit of this run's scans against its own front end (spread up to 11 deg
             between runs of one session on 7 Dec, hence not the default). Noise sigma lidar_cfg sigma_m / sigma_rad. Adds a sensor (lidar) the camera-only methods do
             not use: report GBP runs with it as "GBP (front end + tags + lidar)".
  lidar loops OPTIONAL, separate (cfg lidar_loops, default true): Between factor between two keyframes of the SAME
             robot from lidar scan matching at a revisited place (pipeline.lidar loops). Corrects each robot's own
             front-end drift; does not link robots. Same reporting rule (sensor set named).
  gauge      Soft prior on the first keyframe of the first robot (gauge_sigma 1 m / 1 rad). It only fixes the map's
             overall placement (scoring aligns to the reference anyway) and must not pin the initial estimate: the
             sighting-based initial frame can be off by metres, and on S1 a 1 mm gauge held agv100's start there,
             bending its first 40 s (ATE 0.39 m; 0.06 m with the soft gauge, team 0.157 -> 0.065 m). Every variable also gets a
             negligible prior at its initial value (weak_sigma) so beliefs are proper before messages arrive; it has
             no measurable effect on the solution (gbp_core tests).
  robust     Huber kernel, threshold huber_k (Mahalanobis), on every factor.
Initial values (GBP linearisation points only; every result comes from GBP):
  init "sightings" (default): each robot's front-end trajectory, moved into the first robot's frame by a closed-form
       SE(2) fit (2-point RANSAC + least squares) to its sighting correspondences, chained over the robots with the
       most inliers. One fit per robot pair: A's sightings of B and B's sightings of A measure the same relative
       transform and are pooled (init_pair_both_directions, default on since 2026-12-08; off fits each direction
       separately, which left ADMM on S3B 7 Dec at 0.75 m team ATE vs 0.065 m pooled). Only the initial values
       change; factors and solvers do not. init "origin": every robot starts in the first robot's frame with no
       alignment.
Output: optimised keyframes, carried to every front-end pose by that pose's motion from its keyframe, in one frame.
Robots with no accepted sighting factor to the gauge robot's component are listed separately (not merged).

cfg defaults: the DEFAULTS dict below is the single source (front end, keyframing, noise models, landmark gate,
  solver: damping 0.5, max_iters 400 per outer round, tol 1e-5, relinearisation threshold beta 0.05, lidar and
  lidar_loops on, loading 0.1 with up to 400 outer rounds: diagonal loading for graphs that are not walk-summable (the
  8-robot S4 shared map diverges without it), see gbp_core; loading 0 = plain synchronous GBP with max_iters total).
  Scenario-specific: landmark_ids (the room's wall-tag IDs; the lab uses [0, 1, 2, 3]); see
  pipeline/configs/run.example.json.
  comm (S6 communication replay; None = no simulated link, the normal solve): {"profile": "C0".."C4",
  "c0_median_bytes": the same method's C0 median payload per link per round (needed for capped profiles), "seed": int,
  optional "cap_fraction" / "delay_ms" / "loss" overrides}. Every value crossing robots then goes through
  pipeline.comm.Channel; fleet.json solver.comm holds bytes, messages, losses and rounds.
"""
import json
import math
from collections import Counter, defaultdict
from pathlib import Path

import numpy as np

from pipeline import admm_core, evaluate, gbp_fast, mesa_core, gbp_core as G, lidar as LID, tum
from pipeline.adapters import robot_bag

NAME = "gbp"
KIND = "fleet"
REQUIRES = ("rtabmap_vo",)
INPUTS = ("rgbd", "apriltag")
RUNTIME = "local"
PUB = Path(__file__).resolve().parents[2]
DEFAULTS = dict(front_end="rtabmap_vo", kf_dist_m=0.15, kf_angle_deg=10.0, kf_max_dt_s=2.0,
                odom_sigma_trans=[0.01, 0.05], odom_sigma_rot=[0.005, 0.05], sight_sigma=[0.03, 0.03],
                max_range_m=4.0, max_reproj_px=2.0, max_sightings_per_kf=1, time_tol_ms=100, huber_k=3.0,
                landmarks=True, landmark_sigma=[0.03, 0.03], landmark_sigma_rot=0.1, landmark_max_range_m=6.0, landmark_ids=None, landmark_min_separation_m=1.0,
                gauge_sigma=1.0, weak_sigma=1e3, damping=0.5, max_iters=400, tol=1e-5, relinearise=True, beta=0.05, init="sightings",
                min_init_inliers=6, init_ransac_m=0.3, init_chain="max_inliers", init_consensus_deg=20.0, init_consensus_m=1.5, init_min_distinct=None, init_evidence="pcm", init_burst_gap_s=10.0, init_pcm_sigma=3.0, init_min_evidence=3, init_separate_groups=True, seed=0, lidar=True, lidar_loops=True, lidar_cfg={},
                loading=0.1, outer_iters=400, outer_tol=1e-4, loading_adapt=False, gbp_engine="core",
                init_pair_both_directions=True, lidar_heading="mocap_session", lidar_other_sessions=False, robot_heading=True, sighting_heading_sigma_deg=10.0, heading_ambiguity_min_margin_deg=15.0,
                solver="gbp", admm_rho=1.0, admm_max_iters=500, admm_tol=1e-4, admm_local_steps=2, admm_adapt=True,
                mesa_beta0=2.0, mesa_alpha=1.05, mesa_max_rounds=300, mesa_tol=1e-4, mesa_local_steps=2, mesa_seed=0, mesa_max_step=None, mesa_local_solver="lm",
                comm=None, graph_cache=None)

# Recorded (unflipped, upside-down camera) colour optical frame: x = robot-left, y = physical up, z = forward.
F_O, U_O = np.array([0.0, 0.0, 1.0]), np.array([0.0, 1.0, 0.0])


def compose(a, b):
    return np.array([*(a[:2] + G.rot(a[2]) @ b[:2]), a[2] + b[2]])


def planarise_first(t, P, Q, meta):
    """Causal planarisation (online replay): the floor normal is the declared up axis at the FIRST pose and the origin
    is the first position, so no later sample changes the frame (evaluate.planarise uses whole-run means)."""
    if meta["planar"]:
        return evaluate.planarise(t, P, Q, meta)
    Rq = tum.quat_to_R(Q)
    f = Rq @ np.asarray(meta["forward_axis"], float)
    n = Rq[0] @ np.asarray(meta["up_axis"], float); n /= np.linalg.norm(n)
    c = P[0].copy()
    e1 = f[0] - (f[0] @ n) * n; e1 /= np.linalg.norm(e1)
    e2 = np.cross(n, e1)
    return (np.stack([(P - c) @ e1, (P - c) @ e2], 1), np.arctan2(f @ e2, f @ e1),
            {"method": "declared up axis at the first pose (causal)",
             "basis": {"c": c.tolist(), "e1": e1.tolist(), "e2": e2.tolist(), "n": n.tolist()}})


def relative(a, b):
    return np.array([*(G.rot(a[2]).T @ (b[:2] - a[:2])), G.wrap(b[2] - a[2])])


class Robot:
    def __init__(self, name, traj_dir, lever, cfg):
        self.name = name
        self.t, P, Q, self.meta = tum.read(traj_dir)
        xy, yaw, info = (planarise_first if cfg.get("causal_plane") else evaluate.planarise)(self.t, P, Q, self.meta)
        self.pose = np.column_stack([xy, np.unwrap(yaw)])          # planar front-end poses
        b = info["basis"]
        self.c, self.e1, self.e2 = (np.asarray(b[k], float) for k in ("c", "e1", "e2"))
        self.P, self.R = P, tum.quat_to_R(Q)
        f_s, u_s = np.asarray(self.meta["forward_axis"], float), np.asarray(self.meta["up_axis"], float)
        self.R_s_o = np.stack([f_s, np.cross(u_s, f_s), u_s], 1) @ np.stack([F_O, np.cross(U_O, F_O), U_O], 1).T
        self.cube = -np.asarray(lever, float)                       # cube centre (pivot) in the sensor's planar frame
        # keyframes
        kf, last = [0], 0
        for i in range(1, len(self.t)):
            d = np.linalg.norm(self.pose[i, :2] - self.pose[last, :2])
            a = abs(self.pose[i, 2] - self.pose[last, 2])
            if (d >= cfg["kf_dist_m"] or a >= math.radians(cfg["kf_angle_deg"])
                    or (self.t[i] - self.t[last]) / 1e9 >= cfg["kf_max_dt_s"]):
                kf.append(i); last = i
        if kf[-1] != len(self.t) - 1 and cfg.get("force_last_kf", True):   # online replay: no end-of-data keyframe
            kf.append(len(self.t) - 1)
        self.kf = np.array(kf)

    def index_at(self, t_ns, tol_ns):
        i = int(np.clip(np.searchsorted(self.t, t_ns), 1, len(self.t) - 1))
        j = i - 1 if abs(self.t[i - 1] - t_ns) <= abs(self.t[i] - t_ns) else i
        return j if abs(self.t[j] - t_ns) <= tol_ns else None

    def kf_of(self, i):
        """Keyframe whose pose is closest in time to front-end index i."""
        k = int(np.clip(np.searchsorted(self.kf, i), 0, len(self.kf) - 1))
        if k > 0 and abs(self.kf[k - 1] - i) <= abs(self.kf[k] - i):
            k -= 1
        return k

    def observed_tag_pose_in_body(self, i, t_cam, n_cam):
        """Wall-tag centre and outward-normal heading (recorded optical frame) -> planar (x, y, yaw) in this robot's
        sensor frame at front-end index i. Landmark frame: x-axis = outward normal (into the room)."""
        p = self.P[i] + self.R[i] @ (self.R_s_o @ np.asarray(t_cam, float))
        nv = self.R[i] @ (self.R_s_o @ np.asarray(n_cam, float))
        q = np.array([(p - self.c) @ self.e1, (p - self.c) @ self.e2])
        phi = math.atan2(nv @ self.e2, nv @ self.e1)
        xy = G.rot(self.pose[i, 2]).T @ (q - self.pose[i, :2])
        return np.array([xy[0], xy[1], G.wrap(phi - self.pose[i, 2])])

    def observed_cube_in_body(self, i, cube_cam):
        """Observed cube centre (recorded optical frame) -> this robot's planar sensor frame at front-end index i."""
        p = self.P[i] + self.R[i] @ (self.R_s_o @ np.asarray(cube_cam, float))
        q = np.array([(p - self.c) @ self.e1, (p - self.c) @ self.e2])
        return G.rot(self.pose[i, 2]).T @ (q - self.pose[i, :2])

    def observed_normal_angle_in_body(self, i, normal_cam):
        """Observed face normal (recorded optical frame) -> planar angle relative to this sensor's forward axis."""
        normal = self.R[i] @ (self.R_s_o @ np.asarray(normal_cam, float))
        return G.wrap(math.atan2(normal @ self.e2, normal @ self.e1) - self.pose[i, 2])


def se2_fit(A, B):
    """B ~ R A + t."""
    ma, mb = A.mean(0), B.mean(0)
    U, _, Vt = np.linalg.svd((B - mb).T @ (A - ma))
    R = U @ np.diag([1, np.sign(np.linalg.det(U @ Vt))]) @ Vt
    return R, mb - R @ ma


def mean_pose(poses):
    """Mean of planar poses (x, y, yaw); yaw as a circular mean (front-end yaw is unwrapped, so a plain mean over
    observations from different laps is arbitrary)."""
    P = np.asarray(poses, float)
    return np.array([P[:, 0].mean(), P[:, 1].mean(), math.atan2(np.sin(P[:, 2]).mean(), np.cos(P[:, 2]).mean())])


def ransac_se2(A, B, thr, rng, iters=2000):
    best = np.zeros(len(A), bool)
    for _ in range(iters):
        i, j = rng.choice(len(A), 2, replace=False)
        if np.linalg.norm(A[i] - A[j]) < 0.05:
            continue
        R, t = se2_fit(A[[i, j]], B[[i, j]])
        inl = np.linalg.norm((R @ A.T).T + t - B, axis=1) < thr
        if inl.sum() > best.sum():
            best = inl
    if best.sum() < 2:
        return None
    R, t = se2_fit(A[best], B[best])
    return R, t, int(best.sum())


def _odom_drift(Rr, cfg):
    """Accumulated odometry variance along a robot's keyframes under the graph's own odometry noise model
    (odom_sigma_trans / odom_sigma_rot per keyframe step, independent steps): returns (var_trans(t), var_rot(t))
    as functions of time (s), so the drift variance between two times is the difference."""
    kf = np.asarray(Rr.kf); P = np.asarray(Rr.pose)[kf]; t = np.asarray(Rr.t)[kf] / 1e9
    a0, a1 = cfg["odom_sigma_trans"]; r0, r1 = cfg["odom_sigma_rot"]
    d = np.hypot(*np.diff(P[:, :2], axis=0).T); dth = np.abs(np.diff(np.unwrap(P[:, 2])))
    vt = np.concatenate([[0.0], np.cumsum((a0 + a1 * d) ** 2)])
    vr = np.concatenate([[0.0], np.cumsum((r0 + r1 * dth) ** 2)])
    return (lambda s: float(np.interp(s, t, vt))), (lambda s: float(np.interp(s, t, vr)))


def _max_clique(adj):
    """Maximum clique (Bron-Kerbosch with pivoting); adj: list of neighbour sets. Small graphs only."""
    best = []

    def bk(Rs, P, X):
        nonlocal best
        if not P and not X:
            if len(Rs) > len(best):
                best = list(Rs)
            return
        if len(Rs) + len(P) <= len(best):
            return
        u = max(P | X, key=lambda v: len(adj[v] & P))
        for v in list(P - adj[u]):
            bk(Rs | {v}, P & adj[v], X & adj[v]); P = P - {v}; X = X | {v}
    bk(set(), set(range(len(adj))), set())
    return sorted(best)


def pcm_fit(units, drift_x, drift_y, k_sigma):
    """Pairwise consistency maximisation (Mangelson et al., ICRA 2018) for one robot pair (x, y).
    Each unit is one independent piece of inter-robot evidence: points seen in y's map ("py") and the same points in
    x's map ("px"), the times each robot held them ("ty", "tx") and per-point noise ("sig"). Two units are consistent
    when every distance between their points agrees in both maps within k_sigma of the expected disagreement: both
    robots' odometry drift between the two times (translation, plus heading drift times the distance) and the
    measurement noise. A rigid map-to-map transform preserves these distances whatever it is, so the test needs no
    transform guess. The largest mutually consistent set is fitted. Returns (R, t, n_units, clique) or None."""
    n = len(units)
    adj = [set() for _ in range(n)]
    for i in range(n):
        for j in range(i + 1, n):
            ui, uj = units[i], units[j]
            vtx = abs(drift_x[0](uj["tx"]) - drift_x[0](ui["tx"])); vrx = abs(drift_x[1](uj["tx"]) - drift_x[1](ui["tx"]))
            vty = abs(drift_y[0](uj["ty"]) - drift_y[0](ui["ty"])); vry = abs(drift_y[1](uj["ty"]) - drift_y[1](ui["ty"]))
            ok = True
            for p in range(len(ui["px"])):
                for q in range(len(uj["px"])):
                    dx = np.linalg.norm(ui["px"][p] - uj["px"][q]); dy = np.linalg.norm(ui["py"][p] - uj["py"][q])
                    var = vtx + vty + (vrx + vry) * dx ** 2 + 2 * (ui["sig"][p] ** 2 + uj["sig"][q] ** 2)
                    if abs(dx - dy) > k_sigma * math.sqrt(var):
                        ok = False
                        break
                if not ok:
                    break
            if ok:
                adj[i].add(j); adj[j].add(i)
    clique = _max_clique(adj)
    if not clique:
        return None
    A = np.vstack([units[i]["py"] for i in clique]); B = np.vstack([units[i]["px"] for i in clique])
    if len(A) < 2 or np.ptp(A, axis=0).max() < 1e-6:
        return None
    Rm, t = se2_fit(A, B)
    return Rm, t, len(clique), clique


def _evidence_units(names, R, sightings, lm_obs, lidar_f, cfg):
    """Independent inter-robot evidence per robot pair (x, y), x < y by fleet order, for pcm_fit.
    Sightings: a burst (consecutive sightings of the pair less than init_burst_gap_s apart) is one unit, its points
    averaged; sightings seconds apart share the same drift and viewpoint and are not independent. Shared landmark:
    one unit per landmark seen by both (mean pose in each map; centre and 1 m along the normal). Lidar match: a burst
    of scan matches is one unit (B's keyframe pose in both maps; centre and 1 m ahead)."""
    order = {r: i for i, r in enumerate(names)}
    t_of = lambda r, k: float(R[r].t[R[r].kf[k]]) / 1e9
    s0, s1 = cfg["sight_sigma"]; l0, l1 = cfg["landmark_sigma"]; lrot = cfg["landmark_sigma_rot"]
    lc = {**LID.DEFAULTS, **cfg["lidar_cfg"]}
    raw = defaultdict(list)   # (x, y) -> [(t, kind, px list, py list, sig list, tx, ty)]
    for a, ka, b, kb, z, m_b, rng_m in sightings:
        pa = R[a].pose[R[a].kf[ka]]; pb = R[b].pose[R[b].kf[kb]]
        q_b, q_a = (pb[:2] + G.rot(pb[2]) @ m_b), (pa[:2] + G.rot(pa[2]) @ np.asarray(z)[:2])   # same cube: b's map, a's map
        (x, y), (px, py) = ((a, b), (q_a, q_b)) if order[a] < order[b] else ((b, a), (q_b, q_a))
        raw[(x, y)].append((t_of(a, ka), "sight", [px], [py], [s0 + s1 * rng_m], t_of(x, ka if x == a else kb),
                            t_of(y, kb if y == b else ka)))
    for a, ka, b, kb, z in lidar_f:
        pa = R[a].pose[R[a].kf[ka]]; pb = R[b].pose[R[b].kf[kb]]; qa = compose(pa, z)
        pts_a = [qa[:2] + off * np.array([math.cos(qa[2]), math.sin(qa[2])]) for off in (0.0, 1.0)]
        pts_b = [pb[:2] + off * np.array([math.cos(pb[2]), math.sin(pb[2])]) for off in (0.0, 1.0)]
        sig = [lc["sigma_m"], lc["sigma_m"] + lc["sigma_rad"]]
        (x, y), (px, py) = ((a, b), (pts_a, pts_b)) if order[a] < order[b] else ((b, a), (pts_b, pts_a))
        raw[(x, y)].append((t_of(a, ka), "lidar", px, py, sig, t_of(x, ka if x == a else kb), t_of(y, kb if y == b else ka)))
    units = defaultdict(list)
    for key, rows in raw.items():
        for kind in ("sight", "lidar"):
            rs = sorted((r for r in rows if r[1] == kind), key=lambda r: r[0])
            burst = []
            for r in rs + [None]:
                if burst and (r is None or r[0] - burst[-1][0] > cfg["init_burst_gap_s"]):
                    m = len(burst[0][2])
                    units[key].append({"kind": kind, "n": len(burst),
                                       "px": np.array([np.mean([b_[2][p] for b_ in burst], 0) for p in range(m)]),
                                       "py": np.array([np.mean([b_[3][p] for b_ in burst], 0) for p in range(m)]),
                                       "sig": np.array([np.mean([b_[4][p] for b_ in burst]) for p in range(m)]),
                                       "tx": float(np.mean([b_[5] for b_ in burst])), "ty": float(np.mean([b_[6] for b_ in burst]))})
                    burst = []
                if r is not None:
                    burst.append(r)
    lm_in = defaultdict(list)
    for a, ka, lid, z, rng_m in lm_obs:
        lm_in[(a, lid)].append((compose(R[a].pose[R[a].kf[ka]], z), t_of(a, ka), rng_m))
    for (a, lid), obs_a in lm_in.items():
        for (b, lid2), obs_b in lm_in.items():
            if lid2 != lid or order[b] <= order[a]:
                continue
            pa_, pb_ = mean_pose([o[0] for o in obs_a]), mean_pose([o[0] for o in obs_b])
            pts = lambda p: np.array([p[:2] + off * np.array([math.cos(p[2]), math.sin(p[2])]) for off in (0.0, 1.0)])
            s = l0 + l1 * float(np.mean([o[2] for o in obs_a + obs_b]))
            units[(a, b)].append({"kind": "landmark", "n": len(obs_a) + len(obs_b), "px": pts(pa_), "py": pts(pb_),
                                  "sig": np.array([s, s + lrot]), "tx": float(np.mean([o[1] for o in obs_a])),
                                  "ty": float(np.mean([o[1] for o in obs_b]))})
    return units


def initial_transforms(names, R, sightings, lm_obs, lidar_f, cfg):
    """Initial placement of each robot's front-end map in the first robot's map: {robot: (R 2x2, t)} for the robots
    that could be placed, plus a report. Pairwise SE(2) fits (RANSAC) from sightings, shared landmarks and lidar
    matches, then chained (cfg init_chain):
      "max_inliers" (default): grow from the first robot, each time adding the robot with the single best fit.
      "consensus": merge groups strongest fit first; when two groups meet, place them with the relative transform
        that the most cross-group fits agree on (inliers summed; agreement within init_consensus_deg and
        init_consensus_m at the moving group's centroid), so one wrong fit cannot outvote several consistent ones.
    """
    rng = np.random.default_rng(cfg["seed"])
    T = {names[0]: (np.eye(2), np.zeros(2))}
    init_info = {"method": cfg["init"], "pairs": {}}
    if cfg["init"] == "sightings":
        corr = defaultdict(list)   # (x, y): pts in y's planar map  <->  pts in x's planar map
        for a, ka, b, kb, z, m_b, _ in sightings:
            pa = R[a].pose[R[a].kf[ka]]; pb = R[b].pose[R[b].kf[kb]]
            q_b, q_a = (pb[:2] + G.rot(pb[2]) @ m_b), (pa[:2] + G.rot(pa[2]) @ z)
            if cfg["init_pair_both_directions"] and b < a:   # one fit per robot pair: B's sightings of A join A's of B
                corr[(b, a)].append((q_a, q_b))
            else:
                corr[(a, b)].append((q_b, q_a))
        # shared wall landmarks: the landmark pose estimated in each robot's own map gives two points per landmark
        # (centre and 1 m along its normal), so heading is constrained too
        lm_in = defaultdict(list)
        for a, ka, lid, z, _ in lm_obs:
            lm_in[(a, lid)].append(compose(R[a].pose[R[a].kf[ka]], z))
        for (a, lid), poses in list(lm_in.items()):
            for (b, lid2), poses_b in list(lm_in.items()):
                if lid2 != lid or b == a:
                    continue
                for pa_, pb_ in ((mean_pose(poses), mean_pose(poses_b)),):
                    for off in (0.0, 1.0):
                        qa = pa_[:2] + off * np.array([math.cos(pa_[2]), math.sin(pa_[2])])
                        qb = pb_[:2] + off * np.array([math.cos(pb_[2]), math.sin(pb_[2])])
                        corr[(a, b)].extend([(qb, qa)] * 5)   # weight a shared landmark like 5 sightings
        for a, ka, b, kb, z in lidar_f:   # B keyframe pose in A's map from the scan match: two points
            pa = R[a].pose[R[a].kf[ka]]; pb = R[b].pose[R[b].kf[kb]]; qa = compose(pa, z)
            for off in (0.0, 1.0):
                corr[(a, b)].append((pb[:2] + off * np.array([math.cos(pb[2]), math.sin(pb[2])]),
                                     qa[:2] + off * np.array([math.cos(qa[2]), math.sin(qa[2])])))
        fits = {}
        if cfg["init_evidence"] == "pcm":   # independent evidence units + pairwise consistency (see pcm_fit)
            corr = {}
            drift = {r: _odom_drift(R[r], cfg) for r in names}
            for (x, y), us in _evidence_units(names, R, sightings, lm_obs, lidar_f, cfg).items():
                f = pcm_fit(us, drift[x], drift[y], cfg["init_pcm_sigma"]) if us else None
                n = f[2] if f else 0
                used = n >= cfg["init_min_evidence"]
                if used:
                    fits[(x, y)] = f[:3]                 # maps y's map into x's map
                init_info["pairs"][f"{x}->{y}"] = {"units": len(us), "by_kind": dict(Counter(u["kind"] for u in us)),
                                                   "observations": int(sum(u["n"] for u in us)), "consistent_units": n,
                                                   "consistent_kinds": dict(Counter(us[i]["kind"] for i in f[3])) if f else {},
                                                   "used": used}
        for (a, b), rows in corr.items():
            if len(rows) >= 2:
                f = ransac_se2(np.array([r[0] for r in rows]), np.array([r[1] for r in rows]), cfg["init_ransac_m"], rng)
                # distinct correspondences: a shared landmark enters as 2 points repeated 5 times, so a landmark-only
                # pair always "fits" perfectly; init_min_distinct (None = off) requires real support
                distinct = len({(round(float(r[0][0]), 3), round(float(r[0][1]), 3)) for r in rows})
                enough = cfg["init_min_distinct"] is None or distinct >= cfg["init_min_distinct"]
                if f and f[2] >= cfg["min_init_inliers"] and enough:
                    fits[(a, b)] = f                     # maps b's map into a's map
                init_info["pairs"][f"{a}->{b}"] = {"correspondences": len(rows), "distinct": distinct,
                                                   "inliers": f[2] if f else 0, "used": bool(f and f[2] >= cfg["min_init_inliers"] and enough)}
        if cfg["init_chain"] == "consensus":
            T = _chain_consensus(names, R, fits, cfg, init_info)
        grown = cfg["init_chain"] != "consensus"
        while grown:
            grown = False
            best = None
            for (a, b), (Rm, t, n) in fits.items():
                if a in T and b not in T and (best is None or n > best[0]):
                    best = (n, a, b, Rm, t, False)
                if b in T and a not in T and (best is None or n > best[0]):
                    best = (n, a, b, Rm, t, True)
            if best:
                n, a, b, Rm, t, inv = best
                if not inv:   # b -> a -> root
                    Ra, ta = T[a]; T[b] = (Ra @ Rm, Ra @ t + ta)
                else:         # a -> b (inverse) -> root
                    Rb, tb = T[b]; T[a] = (Rb @ Rm.T, Rb @ (-Rm.T @ t) + tb)
                grown = True
            if not grown and cfg["init_evidence"] == "pcm" and len(T) < len(names):
                # robots the verified fits cannot reach start their own frame (a separate group, solved and scored
                # on its own; see init_separate_groups); grow again from the next unplaced robot
                r0 = next(r for r in names if r not in T)
                T[r0] = (np.eye(2), np.zeros(2)); grown = True
                init_info.setdefault("roots", [names[0]]).append(r0)
    init_info["aligned"] = sorted(T)
    if cfg["init_evidence"] == "pcm":   # groups: robots joined by used fits
        comp = {r: r for r in names}
        def root(r):
            while comp[r] != r:
                r = comp[r]
            return r
        for (a, b) in fits:
            comp[root(b)] = root(a)
        groups = defaultdict(list)
        for r in names:
            groups[root(r)].append(r)
        init_info["groups"] = sorted(groups.values(), key=lambda g_: names.index(g_[0]))
    return T, init_info


def _tf_compose(A, B):   # (A o B)(p) = A(B(p))
    return A[0] @ B[0], A[0] @ B[1] + A[1]


def _tf_inv(A):
    return A[0].T, -A[0].T @ A[1]


def _chain_consensus(names, R, fits, cfg, info):
    comp = {r: r for r in names}                                   # robot -> component id
    Tc = {r: (np.eye(2), np.zeros(2)) for r in names}              # robot map -> its component's frame
    cent = {r: np.mean(np.asarray(R[r].pose)[:, :2], axis=0) for r in names}
    tol_rot, tol_m = math.radians(cfg["init_consensus_deg"]), cfg["init_consensus_m"]
    merges = []
    for (a0, b0), _ in sorted(fits.items(), key=lambda kv: -kv[1][2]):
        A, B = comp[a0], comp[b0]
        if A == B:
            continue
        cands = []                                                 # (inliers, M: B frame -> A frame, edge)
        for (x, y), (Rm, t, n) in fits.items():
            F = (Rm, t)                                            # y's map -> x's map
            if comp[x] == A and comp[y] == B:
                M = _tf_compose(Tc[x], _tf_compose(F, _tf_inv(Tc[y])))
            elif comp[x] == B and comp[y] == A:
                M = _tf_inv(_tf_compose(Tc[x], _tf_compose(F, _tf_inv(Tc[y]))))
            else:
                continue
            cands.append((n, M, f"{x}->{y}"))
        cB = np.mean([Tc[r][0] @ cent[r] + Tc[r][1] for r in names if comp[r] == B], axis=0)
        best = None
        for n, M, e in cands:
            agree = [(n2, e2) for n2, M2, e2 in cands
                     if abs(math.remainder(math.atan2(M2[0][1, 0], M2[0][0, 0]) - math.atan2(M[0][1, 0], M[0][0, 0]),
                                           2 * math.pi)) < tol_rot
                     and np.linalg.norm((M2[0] @ cB + M2[1]) - (M[0] @ cB + M[1])) < tol_m]
            sup = sum(n2 for n2, _ in agree)
            if best is None or (sup, n) > (best[0], best[1]):
                best = (sup, n, M, e, [e2 for _, e2 in agree])
        sup, n, M, e, agree = best
        merges.append({"groups": [sorted(r for r in names if comp[r] == A), sorted(r for r in names if comp[r] == B)],
                       "used": e, "support_inliers": sup, "agreeing_fits": agree,
                       "candidates": {e2: n2 for n2, _, e2 in cands}})
        for r in names:
            if comp[r] == B:
                Tc[r] = _tf_compose(M, Tc[r]); comp[r] = A
    info["consensus_merges"] = merges
    root = names[0]; inv0 = _tf_inv(Tc[root])
    return {r: _tf_compose(inv0, Tc[r]) for r in names if comp[r] == comp[root]}


def _sha256(path):
    import hashlib
    return hashlib.sha256(Path(path).read_bytes()).hexdigest()


def _git_commit():
    import subprocess
    try:
        r = subprocess.run(["git", "-C", str(PUB), "rev-parse", "HEAD"], capture_output=True, text=True, timeout=10)
        dirty = subprocess.run(["git", "-C", str(PUB), "status", "--porcelain", "--", "pipeline"],
                               capture_output=True, text=True, timeout=10).stdout.strip()
        return (r.stdout.strip() + ("+dirty" if dirty else "")) if r.returncode == 0 else None
    except (OSError, subprocess.SubprocessError):
        return None


def provenance(cfg, reg_path, front_end):
    """Where every input of the graph came from (Riyaadh's 8 Dec protocol: graph provenance frozen per run).
    MoCap never enters a measurement, an initial value or the anchor; it enters only through calibration constants
    (lever arms in the registry; with lidar, the per-session lidar and front-end headings), which is recorded here
    so a reader can judge it."""
    return {
        "mocap_in_measurements": False,
        "mocap_in_initial_values": False,
        "mocap_in_anchor": False,
        "edges": {
            "odometry": f"front end '{front_end}' relative motion between consecutive keyframes",
            "sighting": "AprilTag robot-cube detections (pipeline.inputs apriltags.jsonl), cube centre = pivot minus the "
                        "registry lever arm",
            "sighting_heading": "observed cube face normal, quarter-turn ambiguity resolved against the initial values",
            "landmark": "AprilTag wall-tag detections (declared landmark_ids)" if cfg["landmarks"] else None,
            "lidar": "same-time 2D scan matching between robots (pipeline.lidar)" if cfg["lidar"] else None,
            "lidar_heading": {"mocap_session": "MoCap-session calibration constants (lidar minus front-end heading, "
                                               "leave-this-run-out); own fit where unavailable",
                              "own_fit": "this run's scan/front-end hand-eye fit"}.get(cfg["lidar_heading"])
                             if (cfg["lidar"] or cfg["lidar_loops"]) else None,
            "lidar_loop": "same-robot 2D scan matching at revisits (pipeline.lidar)" if cfg["lidar_loops"] else None,
        },
        "initial_values": {"sightings": "front-end trajectories placed by RANSAC SE(2) fits to sighting, shared-landmark "
                                        "and lidar correspondences (sensor data only)" + (
                                            "; both sighting directions pooled per robot pair"
                                            if cfg["init_pair_both_directions"] else "; one fit per sighting direction"),
                           "origin": "every robot starts in the first robot's frame, no alignment"}[cfg["init"]],
        "anchor": f"soft prior on the first keyframe of the first robot (sigma {cfg['gauge_sigma']} m / rad) at its own "
                  "front-end pose",
        "calibration_from_mocap": ["lever_arm_from_pivot_m (registry): sensor origins relative to the MoCap pivot, used "
                                   "for the cube centre of each sighting"],
        "registry": {"path": str(reg_path), "sha256": _sha256(reg_path)},
        "code_commit": _git_commit(),
        "graph_file": "graph.json (variables, initial values, every factor with measurement, information and final "
                      "robust weight; identical input for any back end)",
    }


def export_graph(path, g, R, names, init_mu, cfg):
    """Freeze the exact graph: keyframe stamps, initial values, every factor (kind, variables, measurement,
    information matrix, robust threshold, final Huber weight). Lets GTSAM / GBP / ADMM be run on identical input and
    lets link_check.py score every inter-robot edge against MoCap."""
    def vid(v):
        return list(v) if isinstance(v, tuple) else v
    variables = []
    for v, x0 in init_mu.items():
        rec = {"id": vid(v), "init": [float(a) for a in x0], "final": [float(a) for a in g.mu[v]]}
        if isinstance(v, tuple) and v[0] in R and isinstance(v[1], int):
            rec["t_ns"] = int(R[v[0]].t[R[v[0]].kf[v[1]]])
        variables.append(rec)
    factors = []
    for f in g.factors:
        if f.kind == "weak":
            continue
        rec = {"kind": f.kind, "type": type(f).__name__, "vars": [vid(v) for v in f.vars],
               "z": [float(a) for a in np.atleast_1d(f.z)], "W": np.asarray(f.W, float).tolist(),
               "robust_k": f.k, "weight": float(f.weight)}
        if hasattr(f, "m"):
            rec["offset_in_second"] = [float(a) for a in f.m]
        factors.append(rec)
    path.parent.mkdir(parents=True, exist_ok=True)
    path.write_text(json.dumps({"robots": names, "frame": {r: R[r].meta["frame"] for r in names},
                                "weak_prior_sigma": cfg["weak_sigma"], "variables": variables, "factors": factors}) + "\n")


STATE = ("R", "chi0", "fe", "first", "g", "heading_stats", "init_info", "init_mu", "lidar_f", "lidar_report", "lm_obs",
         "lm_rejected", "lm_seen", "loop_f", "names", "per_pair", "reg_path")
# settings that only affect the solve, not the graph: a cached graph may be reused when everything else matches
SOLVE_ONLY = {"solver", "damping", "max_iters", "tol", "relinearise", "beta", "loading", "outer_iters", "outer_tol",
              "loading_adapt", "gbp_engine",
              "admm_rho", "admm_max_iters", "admm_tol", "admm_local_steps", "admm_adapt", "mesa_beta0", "mesa_alpha",
              "mesa_max_rounds", "mesa_tol", "mesa_local_steps", "mesa_seed", "mesa_max_step", "mesa_local_solver", "comm", "graph_cache"}


def _graph_key(robots, cfg):
    return json.dumps({"robots": list(robots), **{k: cfg[k] for k in sorted(cfg) if k not in SOLVE_ONLY}},
                      sort_keys=True, default=str)


def run(package: Path, robots, out_root: Path, cfg: dict):
    """Build the graph (or load it from cfg["graph_cache"], see below), solve, write outputs.
    graph_cache (S6 replay): a pickle path. If it exists and was built from the same robots and graph settings, the
    graph and initial values are loaded instead of rebuilt; otherwise the graph is built and saved there before the
    solve. Every communication profile then solves the identical graph."""
    import os
    import pickle
    cfg = {**DEFAULTS, **(cfg or {})}
    out_root = Path(out_root)
    cache = Path(cfg["graph_cache"]) if cfg.get("graph_cache") else None
    key = _graph_key(robots, cfg)
    st = None
    if cache is not None and cache.is_file():
        with open(cache, "rb") as fh:
            saved = pickle.load(fh)
        if saved["key"] != key:
            raise ValueError(f"{cache} was built with different robots or graph settings; use a new cache path")
        st = saved["state"]
        print(f"[gbp] graph loaded from {cache}", flush=True)
    if st is None:
        st = _build(package, robots, out_root, cfg)
        st["per_pair"] = {k: dict(v) for k, v in st["per_pair"].items()}   # defaultdict(lambda) does not pickle
        if cache is not None:
            cache.parent.mkdir(parents=True, exist_ok=True)
            tmp = cache.with_suffix(f".tmp{os.getpid()}")
            try:   # a cache failure must never cost the solve
                with open(tmp, "wb") as fh:
                    pickle.dump({"key": key, "state": st}, fh, protocol=pickle.HIGHEST_PROTOCOL)
                tmp.replace(cache)
            except Exception as e:  # noqa: BLE001
                print(f"[gbp] graph cache not written ({type(e).__name__}: {e}); solving anyway", flush=True)
                tmp.unlink(missing_ok=True)
    return _solve_and_write(st, out_root, cfg)


def _build(package: Path, robots, out_root: Path, cfg: dict):
    reg_path = Path(cfg.get("registry") or PUB / "pipeline" / "robots.json")
    reg = json.loads(reg_path.read_text())
    fe = cfg["front_end"]
    R = {}
    for r in robots:
        d = out_root / fe / r
        if (d / "trajectory.tum").is_file():
            meta = json.loads((d / "trajectory.json").read_text())
            R[r] = Robot(r, d, reg["robots"][r]["lever_arm_from_pivot_m"][meta["frame"]], cfg)
    names = [r for r in robots if r in R]
    if len(names) < 2:
        raise RuntimeError(f"gbp needs >= 2 robots with {fe} trajectories; have {names}")
    tol = int(cfg["time_tol_ms"] * 1e6)

    # --- sightings -> (A, kfA, B, kfB, z in A's keyframe frame, range)
    sightings, heading_obs, per_pair, first = [], [], defaultdict(lambda: {"detections": 0, "used": 0}), {}
    lm_obs = []   # (robot, keyframe, landmark id, z = (x, y, yaw) in the robot's keyframe frame, range)
    used_slots = set()
    lm_rejected = defaultdict(int)
    lm_cand = []   # every non-robot tag observation, declared or not, before the association gate
    for a in names:
        path = out_root / "inputs" / a / "apriltags.jsonl"
        if not path.is_file():
            raise RuntimeError(f"{a}: no apriltags.jsonl (preprocessing.apriltag must be enabled)")
        for line in path.read_text().splitlines():
            row = json.loads(line)
            for d in row["detections"]:
                if cfg["landmarks"] and d.get("pose") and d["pose"].get("landmark"):
                    p = d["pose"]
                    if p["range_m"] > cfg["landmark_max_range_m"] or p["reproj_px"] > cfg["max_reproj_px"]:
                        continue
                    ia = R[a].index_at(row["host_stamp_ns"], tol)
                    if ia is None:
                        continue
                    ka = R[a].kf_of(ia)
                    z_i = R[a].observed_tag_pose_in_body(ia, p["t_cam_m"], p["normal_cam"])
                    z = compose(relative(R[a].pose[R[a].kf[ka]], R[a].pose[ia]), z_i)
                    z[2] = G.wrap(z[2])
                    ids = cfg["landmark_ids"]
                    lm_cand.append((a, ka, d["id"], z, p["range_m"], ids is None or d["id"] in ids,
                                    compose(R[a].pose[R[a].kf[ka]], z)[:2]))   # last: position in A's own map
                    continue
                b = f"agv{d['id']}"
                if b == a or b not in R or not d.get("pose") or "cube_centre_cam_m" not in d["pose"]:
                    continue
                key = "-".join(sorted((a, b)))
                per_pair[key]["detections"] += 1
                p = d["pose"]
                if p["range_m"] > cfg["max_range_m"] or p["reproj_px"] > cfg["max_reproj_px"]:
                    continue
                t = row["host_stamp_ns"]
                ia, ib = R[a].index_at(t, tol), R[b].index_at(t, tol)
                if ia is None or ib is None:
                    continue
                ka, kb = R[a].kf_of(ia), R[b].kf_of(ib)
                if (a, ka, b) in used_slots and cfg["max_sightings_per_kf"] <= 1:
                    continue
                used_slots.add((a, ka, b))
                z_i = R[a].observed_cube_in_body(ia, p["cube_centre_cam_m"])
                # move to A's keyframe frame along A's front-end motion; B's point to B's keyframe the same way
                motion_a = relative(R[a].pose[R[a].kf[ka]], R[a].pose[ia])
                z = compose(motion_a, np.array([*z_i, 0.0]))[:2]
                motion_b = relative(R[b].pose[R[b].kf[kb]], R[b].pose[ib])
                m_b = compose(motion_b, np.array([*R[b].cube, 0.0]))[:2]
                sightings.append((a, ka, b, kb, z, m_b, p["range_m"]))
                if cfg["robot_heading"]:
                    if "normal_cam" not in p:
                        raise ValueError(f"{path}: robot tag {d['id']} is missing pose.normal_cam; rebuild shared inputs")
                    normal_i = R[a].observed_normal_angle_in_body(ia, p["normal_cam"])
                    normal_k = G.face_yaw_in_keyframes(normal_i, motion_a[2], motion_b[2])
                    heading_obs.append((a, ka, b, kb, normal_k))
                per_pair[key]["used"] += 1
                first[key] = min(first.get(key, t), t)

    # --- data association gate for room landmarks (measurement-only). The scenario declares its landmark IDs;
    # declared landmarks are single tags metres apart. If, in a robot's OWN front-end map, a declared landmark
    # observation lies within landmark_min_separation_m of an observation of a different tag ID, it belongs to some
    # other multi-tag object (e.g. a calibration board) whose IDs collide with the declared ones: rejected.
    for c in lm_cand:
        a, ka, lid, z, rng_m, declared, pos = c
        if not declared:
            lm_rejected[a] += 1
            continue
        if any(o[0] == a and o[2] != lid and np.linalg.norm(o[6] - pos) < cfg["landmark_min_separation_m"]
               for o in lm_cand):
            lm_rejected[a] += 1
            continue
        if (a, ka, ("L", lid)) in used_slots:
            continue
        used_slots.add((a, ka, ("L", lid)))
        lm_obs.append((a, ka, lid, z, rng_m))

    # --- optional lidar scan-matching factors between robots
    lidar_f, loop_f, lidar_report = [], [], None
    if cfg["lidar"] or cfg["lidar_loops"]:
        cad = reg["cad_base_to_sensor"]
        mxy = (np.array(cad["laser"]["xyz"][:2]) - np.array(cad["camera_link"]["xyz"][:2])).tolist()
        scans, mounts = {}, {}
        for a in names:
            cached = out_root / "inputs" / a / "scans.npz"
            if cached.is_file():
                bag = None
            elif package is None:
                raise FileNotFoundError(f"{cached} is missing and no package is configured to extract it from")
            else:
                bag = robot_bag(package / a if (package / a).is_dir() else package / "sensors" / a)
            scans[a] = LID.extract(bag, out_root / "inputs" / a)
            mounts[a] = mxy   # lidar in the camera's planar frame (CAD, base frame); heading measured in LID
        # lidar heading in the front end's planar frame: MoCap-session lidar heading minus the front end's own heading
        # (both per session, leave-this-run-out; pipeline.lidar_cal). The CAD lever (base axes) is rotated into the
        # front-end frame by the same camera heading. Robots without both values fall back to their own run's fit.
        fixed = {}
        if cfg["lidar_heading"] == "mocap_session":
            from pipeline import lidar_cal
            for a in names:
                t0_s, t1_s = float(scans[a]["t_ns"][0]) / 1e9, float(scans[a]["t_ns"][-1]) / 1e9
                h = lidar_cal.lidar_in_front_end(a, t0_s, t1_s, fe)
                if h is None and cfg["lidar_other_sessions"]:   # no independent same-session value (METHODOLOGY 4)
                    h = lidar_cal.lidar_in_front_end_other_sessions(a, t0_s, t1_s, fe)
                if h is not None:
                    fixed[a] = h
                    mounts[a] = (G.rot(-h["camera_yaw_rad"]) @ np.asarray(mxy, float)).tolist()
        elif cfg["lidar_heading"] != "own_fit":
            raise ValueError(f"lidar_heading must be 'mocap_session' or 'own_fit', not {cfg['lidar_heading']!r}")
        lidar_f, loop_f, lidar_report = LID.factors({a: R[a] for a in names}, scans, mounts, cfg["lidar_cfg"],
                                                    inter=cfg["lidar"], loops=cfg["lidar_loops"],
                                                    log=lambda m: print(m, flush=True), fixed=fixed)
        lidar_report["heading_policy"] = cfg["lidar_heading"]

    # --- initial values
    T, init_info = initial_transforms(names, R, sightings, lm_obs, lidar_f, cfg)
    groups = init_info.get("groups") or [list(names)]
    if cfg["init_evidence"] == "pcm" and cfg["init_separate_groups"] and len(groups) > 1:
        # Groups the verified alignment could not join stay separate maps: inter-robot measurements between them are
        # unverified (no consistent set of >= init_min_evidence independent units), so they do not enter the graph,
        # and a landmark seen by two groups is estimated once per group. Each group is solved in its own frame.
        gi = {r: i for i, grp in enumerate(groups) for r in grp}
        dropped = {"sighting": sum(gi[a] != gi[b] for a, _, b, *_ in sightings),
                   "sighting_heading": sum(gi[a] != gi[b] for a, _, b, *_ in heading_obs),
                   "lidar": sum(gi[a] != gi[b] for a, _, b, *_ in lidar_f)}
        sightings = [o for o in sightings if gi[o[0]] == gi[o[2]]]
        heading_obs = [o for o in heading_obs if gi[o[0]] == gi[o[2]]]
        lidar_f = [o for o in lidar_f if gi[o[0]] == gi[o[2]]]
        lm_obs = [(a, ka, lid if gi[a] == 0 else f"{lid}@g{gi[a]}", z, rng_m) for a, ka, lid, z, rng_m in lm_obs]
        init_info["separate_groups"] = {"groups": groups, "cross_group_measurements_dropped": dropped}

    def init_pose(r, p):
        Rm, t = T.get(r, (np.eye(2), np.zeros(2)))
        return np.array([*(Rm @ p[:2] + t), p[2] + math.atan2(Rm[1, 0], Rm[0, 0])])

    # --- graph
    g = G.Graph()
    for r in names:
        for k, i in enumerate(R[r].kf):
            g.add_var((r, k), init_pose(r, R[r].pose[i]))
    a0, a1 = cfg["odom_sigma_trans"]; r0, r1 = cfg["odom_sigma_rot"]
    for r in names:
        P = R[r].pose
        for k in range(len(R[r].kf) - 1):
            z = relative(P[R[r].kf[k]], P[R[r].kf[k + 1]])
            st = a0 + a1 * float(np.hypot(z[0], z[1])); sr = r0 + r1 * abs(z[2])
            g.add(G.Between([(r, k), (r, k + 1)], z, np.diag([1 / st**2, 1 / st**2, 1 / sr**2]),
                            robust_k=cfg["huber_k"], kind="odometry"))
    s0, s1 = cfg["sight_sigma"]
    for a, ka, b, kb, z, m_b, rng_m in sightings:
        s = s0 + s1 * rng_m
        g.add(G.PointInFrame([(a, ka), (b, kb)], z, np.eye(2) / s**2, m_b, robust_k=cfg["huber_k"]))
    heading_stats = {"enabled": bool(cfg["robot_heading"]), "accepted": 0, "ambiguous": 0,
                     "min_resolved_margin_deg": None, "by_pair": {}}
    if cfg["robot_heading"]:
        sigma_heading = math.radians(cfg["sighting_heading_sigma_deg"])
        min_margin = math.radians(cfg["heading_ambiguity_min_margin_deg"])
        for a, ka, b, kb, normal_k in heading_obs:
            pair = "-".join(sorted((a, b)))
            pair_stats = heading_stats["by_pair"].setdefault(pair, {"accepted": 0, "ambiguous": 0})
            estimate = G.wrap(g.mu[(b, kb)][2] - g.mu[(a, ka)][2])
            yaw, margin = G.resolve_quarter_turn_yaw(normal_k, estimate, min_margin)
            if yaw is None:
                heading_stats["ambiguous"] += 1
                pair_stats["ambiguous"] += 1
                continue
            g.add(G.YawBetween([(a, ka), (b, kb)], [yaw], [[1 / sigma_heading**2]],
                               robust_k=cfg["huber_k"], kind="sighting_heading"))
            heading_stats["accepted"] += 1
            pair_stats["accepted"] += 1
            margin_deg = math.degrees(margin)
            if heading_stats["min_resolved_margin_deg"] is None:
                heading_stats["min_resolved_margin_deg"] = margin_deg
            else:
                heading_stats["min_resolved_margin_deg"] = min(heading_stats["min_resolved_margin_deg"], margin_deg)
    lm_seen = defaultdict(set)
    for a, ka, lid, z, rng_m in lm_obs:
        v = ("L", lid)
        if v not in g.mu:
            g.add_var(v, compose(g.mu[(a, ka)], z))
        s = cfg["landmark_sigma"][0] + cfg["landmark_sigma"][1] * rng_m
        g.add(G.Between([(a, ka), v], z, np.diag([1 / s**2, 1 / s**2, 1 / cfg["landmark_sigma_rot"]**2]),
                        robust_k=cfg["huber_k"], kind="landmark"))
        lm_seen[lid].add(a)
    lc = {**LID.DEFAULTS, **cfg["lidar_cfg"]}
    for a, ka, b, kb, z in lidar_f:
        g.add(G.Between([(a, ka), (b, kb)], z, np.diag([1 / lc["sigma_m"]**2, 1 / lc["sigma_m"]**2, 1 / lc["sigma_rad"]**2]),
                        robust_k=cfg["huber_k"], kind="lidar"))
    for a, ka, _, kb, z in loop_f:
        g.add(G.Between([(a, ka), (a, kb)], z, np.diag([1 / lc["sigma_m"]**2, 1 / lc["sigma_m"]**2, 1 / lc["sigma_rad"]**2]),
                        robust_k=cfg["huber_k"], kind="lidar_loop"))
    for grp in (init_info["separate_groups"]["groups"] if "separate_groups" in init_info else [names]):
        g.add(G.Prior([(grp[0], 0)], g.mu[(grp[0], 0)], np.eye(3) / cfg["gauge_sigma"]**2, kind="gauge"))   # one per frame
    for v in list(g.mu):
        g.add(G.Prior([v], g.mu[v], np.eye(3) / cfg["weak_sigma"]**2, kind="weak"))
    chi0 = g.chi2()
    init_mu = {v: np.array(x, float) for v, x in g.mu.items()}   # the frozen initial values, exported with the graph
    loc = locals()
    return {k: loc[k] for k in STATE}


def _solve_and_write(st, out_root, cfg):
    (R, chi0, fe, first, g, heading_stats, init_info, init_mu, lidar_f, lidar_report, lm_obs, lm_rejected, lm_seen,
     loop_f, names, per_pair, reg_path) = (st[k] for k in STATE)
    ch = None
    if cfg["comm"]:
        from pipeline import comm as CM
        c = cfg["comm"]
        ch = CM.Channel.from_profile(c["profile"], c0_median_bytes=c.get("c0_median_bytes"), seed=c.get("seed", 0),
                                     **{k: c[k] for k in ("cap_fraction", "delay_ms", "loss") if k in c})
    import time
    t_solve = time.perf_counter()
    if cfg["solver"] == "admm":   # same graph and initial values; only the distributed solver differs
        sol = admm_core.solve(g, names, rho=cfg["admm_rho"], max_iters=cfg["admm_max_iters"], tol=cfg["admm_tol"],
                              local_steps=cfg["admm_local_steps"], adapt=cfg["admm_adapt"],
                              log=lambda m: print(m, flush=True), channel=ch)
    elif cfg["solver"] == "mesa":   # MESA (McGann et al. ICRA 2024): edge-based on-manifold consensus ADMM
        sol = mesa_core.solve(g, names, beta0=cfg["mesa_beta0"], alpha=cfg["mesa_alpha"], max_rounds=cfg["mesa_max_rounds"],
                              tol=cfg["mesa_tol"], local_steps=cfg["mesa_local_steps"], seed=cfg["mesa_seed"],
                              log=lambda m: print(m, flush=True), channel=ch, max_step=cfg["mesa_max_step"],
                              local_solver=cfg["mesa_local_solver"])
    elif cfg["solver"] == "gbp":
        # gbp_engine "fast" (pipeline.gbp_fast): vectorised, same algorithm and channel; test_gbp_fast.py checks
        # identical iterations, relinearisations, channel counts and means to 1e-6 m against gbp_core
        solve = g.solve if cfg.get("gbp_engine", "core") == "core" else (lambda **k: gbp_fast.solve(g, **k))
        sol = solve(max_iters=cfg["max_iters"], damping=cfg["damping"], tol=cfg["tol"],
                      relinearise=cfg["relinearise"], beta=cfg["beta"], log=lambda m: print(m, flush=True),
                      loading=cfg["loading"], outer_iters=cfg["outer_iters"], outer_tol=cfg["outer_tol"],
                      loading_adapt=cfg["loading_adapt"],
                      channel=ch, agents=names)
    else:
        raise ValueError(f"unknown solver {cfg['solver']!r} (gbp, admm or mesa)")
    sol["solve_wall_s"] = round(time.perf_counter() - t_solve, 3)
    if ch is not None:
        sol["comm"] = ch.stats()

    # --- components reachable from the gauge robot through sighting factors
    links = defaultdict(set)
    for f in g.factors:
        if f.kind in ("sighting", "lidar") and f.weight > 0.5:
            ra, rb = f.vars[0][0], f.vars[1][0]
            links[ra].add(rb); links[rb].add(ra)
    lm_link = defaultdict(set)
    for f in g.factors:
        if f.kind == "landmark" and f.weight > 0.5:
            lm_link[f.vars[1][1]].add(f.vars[0][0])
    for lid, rs in lm_link.items():
        for x in rs:
            links[x] |= rs - {x}
    comps, seen = [], set()
    for r in names:
        if r in seen:
            continue
        comp, stack = [], [r]
        while stack:
            x = stack.pop()
            if x in seen:
                continue
            seen.add(x); comp.append(x); stack.extend(links[x])
        comps.append(sorted(comp, key=names.index))

    # --- output: every front-end pose carried by its motion from its keyframe
    out = out_root / ((cfg["solver"] if cfg["solver"] in ("admm", "mesa") else NAME) + ("_lidar" if cfg["lidar"] else "") + ("_lidarloops" if cfg["lidar_loops"] else ""))
    for r in names:
        rob = R[r]; rows = []
        for i in range(len(rob.t)):
            k = rob.kf_of(i)
            p = compose(g.mu[(r, k)], relative(rob.pose[rob.kf[k]], rob.pose[i]))
            rows.append((int(rob.t[i]), p[0], p[1], 0.0, 0.0, 0.0, math.sin(p[2] / 2), math.cos(p[2] / 2)))
        tum.write(out / r, rows, {"algorithm": out.name, "robot": r, "frame": rob.meta["frame"], "up_axis": [0, 0, 1],
                                  "forward_axis": [1, 0, 0], "metric": True, "planar": True, "front_end": fe,
                                  "source": {"admm": "consensus ADMM (pipeline.admm_core)", "mesa": "MESA edge consensus ADMM (pipeline.mesa_core)"}.get(
                                      cfg["solver"], "standard GBP (pipeline.gbp_core)") + " keyframe means, carried to front-end rate"})
    kinds = defaultdict(int); down = defaultdict(int)
    for f in g.factors:
        kinds[f.kind] += 1
        if f.weight < 1.0:
            down[f.kind] += 1
    try:   # never lose a long solve's results to the export
        export_graph(out / "graph.json", g, R, names, init_mu, cfg); graph_export = "graph.json"
    except Exception as e:  # noqa: BLE001
        graph_export = f"FAILED: {type(e).__name__}: {e}"; print(f"[gbp] graph export {graph_export}", flush=True)
    fleet = {"front_end": fe, "robots": names, "keyframes": {r: int(len(R[r].kf)) for r in names},
             "factors": dict(kinds), "huber_downweighted": dict(down), "solver": sol,
             "chi2_initial": chi0, "chi2_final": g.chi2(), "init": init_info,
             "sighting_pairs": {k: {**v, "first_sighting_host_ns": first.get(k)} for k, v in per_pair.items()},
             "landmarks": {str(lid): {"seen_by": sorted(rs), "observations": sum(1 for o in lm_obs if o[2] == lid),
                                     "estimate_xy_yaw": [float(v) for v in g.mu[("L", lid)]]}
                           for lid, rs in lm_seen.items()},
             "landmark_tag_size_m": {a: json.loads((out_root / "inputs" / a / "inputs.json").read_text()).get("apriltags", {}).get("landmark_tag_size_m") for a in names}, "landmark_detections_rejected": dict(lm_rejected),
             "shared_frame_groups": [c for c in comps if len(c) > 1], "components": comps,
             "inter_robot_loops": {"messages": sum(v["detections"] for v in per_pair.values()),
                                   "accepted": int(kinds.get("sighting", 0) - down.get("sighting", 0))},
             "robot_heading_observations": heading_stats,
             "lidar": lidar_report and {**lidar_report, "factors_used": len(lidar_f), "loop_factors_used": len(loop_f),
                                        "factors_downweighted": int(down.get("lidar", 0))},
             "settings": {k: cfg[k] for k in DEFAULTS},
             "provenance": {**provenance(cfg, reg_path, fe), "graph_export": graph_export}}
    (out / "fleet.json").write_text(json.dumps(fleet, indent=1, default=float) + "\n")
    return {"solver": sol, "factors": dict(kinds), "shared_frame_groups": fleet["shared_frame_groups"],
            "init_aligned": init_info["aligned"]}
