"""online.py: causal incremental replay of the GBP fleet back end (S6, Riyaadh's 9 Dec protocol).

The batch back end (pipeline.fleet.gbp) builds the whole-run graph first and then solves it. This module replays the
same sensor-derived constraints in time order instead. At each 100 ms tick (pipeline.comm.ROUND_S, one GBP round),
a robot uses only:
  * its own data recorded so far;
  * what the simulated link (pipeline.comm.Channel) has delivered to it.
Batch stays the labelled final-accuracy reference.

What is causal (every candidate carries t_avail, the time of the last sample it needs; it is released at t >= t_avail)
  frame      Each robot's floor plane is taken from its first pose (gbp.planarise_first). No end-of-data keyframe
             is added (force_last_kf off).
  keyframe   An observation is attached to its nearest keyframe (as in batch), decided once the next keyframe
             exists.
  sightings  Robot A detects robot B at A's keyframe ka.
             * A sends a request to B (kb, observation time, A's point in A's own map).
             * B replies with its keyframe pose in B's map and B's cube offset.
             * Pair evidence: A's map point <-> B's map point. It is held by the lower-index robot of the pair.
             * The PointInFrame factor needs B's reply. The heading factor resolves the quarter turn from the current
               frame transforms (as batch does from the initial values).
  landmarks  Gate: a declared tag is rejected when an EARLIER observation by the same robot of a different ID lies
             within landmark_min_separation_m in that robot's own map.
             * Each robot keeps its own variable per landmark and broadcasts its running mean landmark pose in its own
               map (3 numbers, keep-last).
             * Two robots' variables of the same landmark are tied by an equality factor
               (lm_equality_sigma) once their frames are merged. Batch shares one variable instead.
  lidar      Inter-robot:
             * B sends A (lower index) the submap of B's keyframe nearest in time to A's keyframe.
             * Size on the link: occupied submap_cell_m cells x submap_bytes_per_cell.
             * A then matches the submaps. The pair-consistency set is recomputed over the accepted matches so far;
               factors join or leave as the largest consistent set changes.
             Loops: each new keyframe is matched against the nearest EARLIER keyframe (>= loop_min_gap_s ago).
             * Available 1 s after the keyframe, because submaps use +-1 s.
             * Only robots with a session lidar heading (calibration/lidar + camera_yaw) use lidar. The own-run
               hand-eye fit needs the whole run and is not causal, so those robots have no lidar online.
  merging    Each robot starts in its own odometry frame (soft gauge on its first keyframe).
             * The lower-index robot of a pair fits SE(2) by RANSAC to the pair evidence received so far: sightings
               both ways, shared-landmark means (weight 5, as batch), consistent lidar matches.
             * When the fit reaches min_init_inliers, that robot broadcasts a merge (frame B -> frame A).
             * Every robot keeps a union-find of frames, and the lower-index root stays.
             * Merges are retransmitted every merge_retx_rounds until delivered: an idealised ack, not counted.
             * A robot whose root changes moves all of its stored state rigidly (means, linearisations, messages;
               exact for these factors). The root it leaves drops its gauge.
             * Every message on the link is tagged with its sender's frame. A receiver holds a message it cannot yet
               convert (it has not heard the merge) until it can.
             * An inter-robot factor is active only when its host sees both robots in one frame.
  GBP        Same factors, noise, robust kernel, damping, relinearisation rule and diagonal loading as batch.
             * The loading priors are re-centred every recenter_ticks; batch re-centres per outer round.
             * Factor host = observing robot (lower index for lidar and landmark equality).
             * Variable-to-factor and factor-to-variable messages crossing robots go through the channel, as in the
               batch S6 replay. The variable side's mean (and frame tag) travels with its cavity.
Not modelled: payload headers; retransmission of anything but merges; computation time (one round per tick).

Outputs (out_root / NAME):
  <robot>/trajectory.tum  final keyframe estimates carried to every front-end pose.
  causal/<robot>.csv      per snapshot_s: tick time, root frame, component size, latest keyframe estimate.
  events.jsonl            per inter-robot constraint: observation, availability, sends, deliveries, activation.
  merges.json             every merge: decider, frames, inliers, issue time, delivery per robot.
  fleet.json              counts, link stats (comm), runtime, settings.
"""
import json
import math
import pickle
import time
from collections import defaultdict
from pathlib import Path

import numpy as np

from pipeline import comm as CM, gbp_core as G, lidar as LID, tum
from pipeline.fleet import gbp as B

NAME = "gbp_online"
KIND = "fleet"
REQUIRES = ("rtabmap_vo",)
INPUTS = ("rgbd", "apriltag")
RUNTIME = "local"
DEFAULTS = {**B.DEFAULTS, "causal_plane": True, "lidar_other_sessions": True, "force_last_kf": False, "drain_s": 60.0, "snapshot_s": 1.0,
            "recenter_ticks": 10, "lm_equality_sigma": [0.01, 0.01], "submap_cell_m": 0.05,
            "submap_bytes_per_cell": 4, "merge_retx_rounds": 5, "merge_min_spread_m": 1.0, "t_end_s": None, "candidate_cache": None,
            "comm": {"profile": "C0", "seed": 0}}
GRAPH_KEYS = ("front_end", "kf_dist_m", "kf_angle_deg", "kf_max_dt_s", "max_range_m", "max_reproj_px",
              "max_sightings_per_kf", "time_tol_ms", "landmarks", "landmark_max_range_m", "landmark_ids",
              "landmark_min_separation_m", "lidar", "lidar_loops", "lidar_cfg", "lidar_heading", "lidar_other_sessions", "robot_heading",
              "registry")
compose, relative = B.compose, B.relative


def tum_time_ns(line):
    from pipeline.evaluate import ns_of
    return ns_of(line.split()[0])


def first_time_ns(results, robot, front_end="rtabmap_vo"):
    for line in (Path(results) / front_end / robot / "trajectory.tum").read_text().splitlines():
        if line.strip() and not line.startswith("#"):
            return tum_time_ns(line)


def inverse(p):
    return np.array([*(-(G.rot(p[2]).T @ p[:2])), -p[2]])


def _block_A(phi, n):
    c, s = math.cos(phi), math.sin(phi)
    A = np.zeros((3 * n, 3 * n))
    for i in range(n):
        A[3 * i:3 * i + 2, 3 * i:3 * i + 2] = [[c, -s], [s, c]]; A[3 * i + 2, 3 * i + 2] = 1.0
    return A


def xf_gauss(eta, Lam, D):
    """Information-form Gaussian over n stacked planar poses, under the rigid frame change x' = compose(D, x) applied
    to every pose (affine: x' = A x + c). Exact, also for singular Lam."""
    n = len(eta) // 3
    A = _block_A(D[2], n); c = np.tile(np.asarray(D, float), n)
    L2 = A @ Lam @ A.T
    return A @ eta + L2 @ c, L2


def xf_stack(x, D):
    return np.concatenate([compose(D, x[3 * i:3 * i + 3]) for i in range(len(x) // 3)])


# ------------------------------------------------------------------ candidate extraction (timed, cached)
def _kf_causal(rob, i):
    """Nearest keyframe to front-end index i (batch rule: index distance, earlier on ties) and the time at which that
    choice is known (the next keyframe must exist). None when it cannot be decided from the data."""
    k = int(np.searchsorted(rob.kf, i))
    if k < len(rob.kf) and rob.kf[k] == i:
        return k, int(rob.t[i])
    if k >= len(rob.kf):
        return None
    if k > 0 and abs(rob.kf[k - 1] - i) <= abs(rob.kf[k] - i):
        return k - 1, int(rob.t[rob.kf[k]])
    return k, int(rob.t[rob.kf[k]])


def _cells(P, res):
    return int(len(np.unique(np.floor(P / res).astype(np.int64), axis=0))) if len(P) else 0


def extract(out_root, robots, cfg, log=print):
    """Robots and every timed candidate. Returns a dict (pickled by run() when candidate_cache is set)."""
    out_root = Path(out_root)
    reg_path = Path(cfg.get("registry") or B.PUB / "pipeline" / "robots.json")
    reg = json.loads(reg_path.read_text())
    fe = cfg["front_end"]
    R = {}
    for r in robots:
        d = out_root / fe / r
        if (d / "trajectory.tum").is_file():
            meta = json.loads((d / "trajectory.json").read_text())
            R[r] = B.Robot(r, d, reg["robots"][r]["lever_arm_from_pivot_m"][meta["frame"]], cfg)
    names = [r for r in robots if r in R]
    tol = int(cfg["time_tol_ms"] * 1e6)
    KT = {r: R[r].t[R[r].kf].astype(np.int64) for r in names}
    ev, lm_cand, used = [], [], set()
    per_pair = defaultdict(lambda: {"detections": 0, "used": 0})
    for a in names:
        path = out_root / "inputs" / a / "apriltags.jsonl"
        for line in path.read_text().splitlines():
            row = json.loads(line)
            t = int(row["host_stamp_ns"])
            for d in row["detections"]:
                p = d.get("pose")
                if cfg["landmarks"] and p and p.get("landmark"):
                    if p["range_m"] > cfg["landmark_max_range_m"] or p["reproj_px"] > cfg["max_reproj_px"]:
                        continue
                    ia = R[a].index_at(t, tol)
                    if ia is None or (kc := _kf_causal(R[a], ia)) is None:
                        continue
                    ka, t_dec = kc
                    z = compose(relative(R[a].pose[R[a].kf[ka]], R[a].pose[ia]),
                                R[a].observed_tag_pose_in_body(ia, p["t_cam_m"], p["normal_cam"]))
                    z[2] = G.wrap(z[2])
                    ids = cfg["landmark_ids"]
                    lm_cand.append({"kind": "lm", "a": a, "ka": ka, "lid": d["id"], "z": z, "rng": p["range_m"],
                                    "declared": ids is None or d["id"] in ids, "t_obs": t,
                                    "pos": compose(R[a].pose[R[a].kf[ka]], z)[:2],
                                    "t_avail": max(t, int(R[a].t[ia]), t_dec, int(KT[a][ka]))})
                    continue
                b = f"agv{d['id']}"
                if b == a or b not in R or not p or "cube_centre_cam_m" not in p:
                    continue
                key = "-".join(sorted((a, b)))
                per_pair[key]["detections"] += 1
                if p["range_m"] > cfg["max_range_m"] or p["reproj_px"] > cfg["max_reproj_px"]:
                    continue
                ia, ib = R[a].index_at(t, tol), R[b].index_at(t, tol)
                if ia is None or ib is None:
                    continue
                ca, cb = _kf_causal(R[a], ia), _kf_causal(R[b], ib)
                if ca is None or cb is None:
                    continue
                (ka, ta_dec), (kb, tb_dec) = ca, cb
                if (a, ka, b) in used and cfg["max_sightings_per_kf"] <= 1:
                    continue
                used.add((a, ka, b))
                motion_a = relative(R[a].pose[R[a].kf[ka]], R[a].pose[ia])
                z = compose(motion_a, np.array([*R[a].observed_cube_in_body(ia, p["cube_centre_cam_m"]), 0.0]))[:2]
                motion_b = relative(R[b].pose[R[b].kf[kb]], R[b].pose[ib])
                m_b = compose(motion_b, np.array([*R[b].cube, 0.0]))[:2]
                normal_k = None
                if cfg["robot_heading"]:
                    normal_k = G.face_yaw_in_keyframes(R[a].observed_normal_angle_in_body(ia, p["normal_cam"]),
                                                       motion_a[2], motion_b[2])
                ev.append({"kind": "sight", "a": a, "ka": ka, "b": b, "kb": kb, "z": z, "m_b": m_b,
                           "rng": p["range_m"], "normal_k": normal_k, "t_obs": t,
                           "t_avail": max(t, int(R[a].t[ia]), int(R[b].t[ib]), ta_dec, tb_dec,
                                          int(KT[a][ka]), int(KT[b][kb]))})
                per_pair[key]["used"] += 1
    # causal landmark gate: earlier observations only (batch compares against the whole run)
    lm_cand.sort(key=lambda c: (c["t_avail"], c["a"], c["t_obs"]))
    lm_rejected, seen_pos = defaultdict(int), defaultdict(list)
    for c in lm_cand:
        a = c["a"]
        bad = not c["declared"] or any(lid != c["lid"] and np.linalg.norm(pos - c["pos"]) < cfg["landmark_min_separation_m"]
                                       for lid, pos in seen_pos[a])
        seen_pos[a].append((c["lid"], c["pos"]))
        if bad:
            lm_rejected[a] += 1; continue
        if (a, c["ka"], ("L", c["lid"])) in used:
            continue
        used.add((a, c["ka"], ("L", c["lid"])))
        ev.append(c)

    lidar_report = {"robots": [], "excluded": [], "pairs": {}, "loops": {}}
    if cfg["lidar"] or cfg["lidar_loops"]:
        from pipeline import lidar_cal
        lc = {**LID.DEFAULTS, **cfg["lidar_cfg"]}
        cad = reg["cad_base_to_sensor"]
        mxy = np.array(cad["laser"]["xyz"][:2]) - np.array(cad["camera_link"]["xyz"][:2])
        L = {}
        for a in names:
            scans = LID.extract(None, out_root / "inputs" / a)
            t0_s, t1_s = float(scans["t_ns"][0]) / 1e9, float(scans["t_ns"][-1]) / 1e9
            h = lidar_cal.lidar_in_front_end(a, t0_s, t1_s, fe) if cfg["lidar_heading"] == "mocap_session" else None
            if h is None and cfg["lidar_heading"] == "mocap_session" and cfg["lidar_other_sessions"]:
                h = lidar_cal.lidar_in_front_end_other_sessions(a, t0_s, t1_s, fe)   # independent, so causal
            if h is not None:
                lidar_report.setdefault("heading_source", {})[a] = h["source"]
            if h is None:                     # the own-run hand-eye fit is not causal: no lidar for this robot online
                lidar_report["excluded"].append(a); continue
            lr = LID.LidarRobot(R[a], scans, (G.rot(-h["camera_yaw_rad"]) @ mxy).tolist(), lc)
            lr.mirror = bool(h["mirror"]); lr.mount[2] = h["phi_rad"]
            L[a] = lr
        lidar_report["robots"] = list(L)
        sub_cache = {}

        def sub(n, k):
            if (n, k) not in sub_cache:
                sub_cache[(n, k)] = L[n].submap(k)
            return sub_cache[(n, k)]
        lag = int(lc["submap_s"] * 1e9) + int(lc["max_dt_ms"] * 1e6)
        for r in (list(L) if cfg["lidar_loops"] else []):
            rb = R[r]; P = rb.pose[rb.kf]; T = KT[r] / 1e9
            S = np.concatenate([[0.0], np.cumsum(np.hypot(*np.diff(P[:, :2], axis=0).T))])
            tried = acc = rej = 0; done = set()
            for kb in range(0, len(rb.kf), lc["loop_stride"]):
                past = T[kb] - T >= lc["loop_min_gap_s"]
                if not past.any():
                    continue
                d = np.where(past, np.hypot(*(P[:, :2] - P[kb, :2]).T), np.inf)
                ka = int(np.argmin(d))
                if d[ka] > lc["loop_radius_m"] or (ka // lc["loop_stride"], kb // lc["loop_stride"]) in done:
                    continue
                done.add((ka // lc["loop_stride"], kb // lc["loop_stride"]))
                A_, B_ = sub(r, ka), sub(r, kb)
                if len(A_) < 60 or len(B_) < 60:
                    continue
                tried += 1
                m = LID.match(A_, B_, lc)
                if not m["accepted"]:
                    continue
                z = LID.inverse(m["T"]); pred = relative(P[ka], P[kb]); dist = abs(S[kb] - S[ka])
                if (math.hypot(*(z[:2] - pred[:2])) > lc["loop_max_dev_m"] + lc["loop_dev_per_m"] * dist or
                        math.degrees(abs(LID.wrap(z[2] - pred[2]))) > lc["loop_max_dev_deg"] + lc["loop_dev_deg_per_m"] * dist):
                    rej += 1; continue
                acc += 1
                ev.append({"kind": "loop", "a": r, "ka": ka, "kb": kb, "z": z, "t_avail": int(KT[r][kb]) + lag})
            lidar_report["loops"][r] = {"tried": tried, "accepted": acc, "rejected_by_drift_gate": rej}
            log(f"[online] {r} loops: {tried} tried, {acc} accepted, {rej} rejected by drift gate")
        lnames = list(L)
        for ia_, a in enumerate(lnames if cfg["lidar"] else []):
            for b in lnames[ia_ + 1:]:
                ra, rb = R[a], R[b]; tried = acc = 0
                for ka in range(0, len(ra.kf), lc["kf_stride"]):
                    ta = int(KT[a][ka])
                    kb = int(np.argmin(np.abs(KT[b] - ta)))
                    if abs(int(KT[b][kb]) - ta) > lc["max_dt_ms"] * 1e6 * 5:
                        continue
                    if KT[b][kb] <= ta:                  # nearest is known once B has a keyframe after ta
                        if kb + 1 >= len(KT[b]):
                            continue
                        dec = int(KT[b][kb + 1])
                    else:
                        dec = int(KT[b][kb])
                    A_, B_ = sub(a, ka), sub(b, kb)
                    if len(A_) < 60 or len(B_) < 60:
                        continue
                    tried += 1
                    m = LID.match(A_, B_, lc)
                    z = LID.inverse(m["T"]) if m["accepted"] else None
                    acc += bool(m["accepted"])
                    ev.append({"kind": "lidar", "a": a, "ka": ka, "b": b, "kb": kb, "accepted": bool(m["accepted"]),
                               "z": z, "cells": _cells(B_, cfg["submap_cell_m"]),
                               "off": None if z is None else compose(compose(ra.pose[ra.kf[ka]], z), inverse(rb.pose[rb.kf[kb]])),
                               "t_avail": max(max(ta, int(KT[b][kb])) + lag, dec + 0)})
                lidar_report["pairs"][f"{a}-{b}"] = {"tried": tried, "accepted_matches": acc}
                log(f"[online] lidar {a}-{b}: {tried} tried, {acc} accepted")
    ev.sort(key=lambda e: (e["t_avail"], e["kind"], e["a"], e.get("ka", 0)))
    for i, e in enumerate(ev):
        e["id"] = i
    return {"R": R, "names": names, "events": ev, "per_pair": dict(per_pair), "lm_rejected": dict(lm_rejected),
            "lidar_report": lidar_report, "reg_path": str(reg_path)}


# ------------------------------------------------------------------ per-robot frame view
class Frames:
    """Union-find over robot odometry frames (one robot's view). parent[x] = (y, D): pose in frame y = compose(D, pose
    in frame x). The root of a set is its lowest-index robot."""

    def __init__(self, names):
        self.idx = {r: i for i, r in enumerate(names)}
        self.parent = {r: (r, np.zeros(3)) for r in names}

    def find(self, x):
        D = np.zeros(3)
        while self.parent[x][0] != x:
            y, Dxy = self.parent[x]
            D = compose(Dxy, D); x = y
        return x, D

    def union(self, x, y, D_xy):
        """Frame x -> frame y. False when already one set."""
        rx, Dx = self.find(x); ry, Dy = self.find(y)
        if rx == ry:
            return False
        D = compose(compose(Dy, D_xy), inverse(Dx))      # root(x) -> root(y)
        if self.idx[ry] < self.idx[rx]:
            self.parent[rx] = (ry, D)
        else:
            self.parent[ry] = (rx, inverse(D))
        return True

    def members(self, x):
        r = self.find(x)[0]
        return [y for y in self.parent if self.find(y)[0] == r]


def build_view(names, merges):
    """Frames from a set of merges applied in canonical order (issue time, decider index, id): order-independent."""
    idx = {r: i for i, r in enumerate(names)}
    v = Frames(names)
    for m in sorted(merges, key=lambda m: (m["t_issue"], idx[m["decider"]], m["id"])):
        v.union(m["from"], m["to"], np.asarray(m["D"], float))
    return v


# ------------------------------------------------------------------ engine
class Engine:
    def __init__(self, cand, cfg, channel, log=print):
        self.c, self.cfg, self.ch, self.log = cand, cfg, channel, log
        self.R, self.names = cand["R"], cand["names"]
        self.idx = {r: i for i, r in enumerate(self.names)}
        self.KT = {r: self.R[r].t[self.R[r].kf].astype(np.int64) for r in self.names}
        self.t0 = min(int(self.R[r].t[0]) for r in self.names)
        self.view = {r: Frames(self.names) for r in self.names}
        self.known = {r: [] for r in self.names}                     # merge ids this robot has, canonical order
        self.root = {r: (r, np.zeros(3)) for r in self.names}       # last applied (root, D own frame -> root)
        self.seen = {r: {o: (o, np.zeros(3)) for o in self.names} for r in self.names}   # last applied view
        self.mu = {r: {} for r in self.names}                        # owned variables -> mean in own root frame
        self.unary = {r: {} for r in self.names}                     # v -> {"weak": (z, W), "gauge": ..., "load": ...}
        self.local = {r: defaultdict(list) for r in self.names}      # v -> hosted factors touching v
        self.rx = {r: {} for r in self.names}                        # (fid, v) -> (eta, Lam) delivered f2v
        self.rx_src = {r: {} for r in self.names}                    # (fid, v) -> host
        self.hosted = {r: [] for r in self.names}
        self.fac = {}                                                # fid -> factor
        self.nk = {r: 0 for r in self.names}                         # keyframes revealed
        self.buffer = {r: {} for r in self.names}                    # (src, key) -> value waiting for a frame
        self.lm_own = {r: defaultdict(list) for r in self.names}     # lid -> own-map landmark poses
        self.lm_heard = {r: {} for r in self.names}                  # (other, lid) -> mean pose in other's map
        self.ev_pair = defaultdict(lambda: {"pts": [], "lm": {}, "lidar": [], "dirty": False, "evals": 0})
        self.lid_match = defaultdict(list)                           # (a, b) at a -> accepted lidar matches
        self.lid_fac = {}                                            # event id -> factor
        self.lm_eq = {}                                              # (host, other, lid) -> factor
        self.pending_sight = {}                                      # event id -> dict
        self.merges, self.merge_out = [], {}                         # merge log; (mid, dst) -> last send round
        self.trace = {}                                              # event id -> trace dict
        self.snap = {r: [] for r in self.names}
        self.fid = 0
        self.tick = 0
        self.ei = 0
        self.stats = defaultdict(int)
        lc = {**LID.DEFAULTS, **cfg["lidar_cfg"]}
        self.W_lidar = np.diag([1 / lc["sigma_m"] ** 2, 1 / lc["sigma_m"] ** 2, 1 / lc["sigma_rad"] ** 2])
        self.lc = lc
        self.sigma_heading = math.radians(cfg["sighting_heading_sigma_deg"])
        self.min_margin = math.radians(cfg["heading_ambiguity_min_margin_deg"])
        self.relins = 0
        self.rx_keys = {r: {} for r in self.names}                   # v -> [(fid, v)] remote factors heard from
        self.first_rx = {}                                           # robot -> first tick anything it sent arrived

    # --- helpers
    def owner(self, v):
        return v[0] if v[0] != "L" else v[2]

    def t_ns(self, tick=None):
        return self.t0 + int(round((self.tick if tick is None else tick) * CM.ROUND_S * 1e9))

    def tag(self, r):
        return float(self.idx[self.root[r][0]])

    def conv(self, r, tag_idx):
        """Transform from the frame named by tag_idx into r's current root frame, or None if r cannot yet."""
        f = self.names[int(tag_idx)]
        root, D = self.view[r].find(f)
        return D if root == self.root[r][0] else None

    def add_factor(self, host, f, active=False):
        f.id = self.fid; self.fid += 1
        f.host, f.active = host, False
        f.remote = [v for v in f.vars if self.owner(v) != host]
        f.rcav, f.rmu, f.guess = {}, {}, {}
        self.fac[f.id] = f
        self.hosted[host].append(f)
        for v in f.vars:
            if v not in f.remote:
                self.local[host][v].append(f)
        if active:
            self.activate(f)
        return f

    def x_of(self, f):
        """Linearisation point at the host: own means; remote: delivered mean, else the host's guess."""
        h = f.host; parts = []
        for v in f.vars:
            if v not in f.remote:
                parts.append(self.mu[h][v])
            elif v in f.rmu:
                parts.append(f.rmu[v])
            else:
                parts.append(self.guess(f, v))
        return np.concatenate(parts)

    def guess(self, f, v):
        """Remote variable's pose in the host's root frame from what the host was sent (pose in the owner's map)."""
        p_fe = f.guess[v]
        root, D = self.view[f.host].find(self.owner(v))
        return compose(D, p_fe)

    def can_activate(self, f):
        h = f.host
        if any(v not in self.mu[h] for v in f.vars if v not in f.remote):
            return False
        if any(v not in f.rmu and v not in f.guess for v in f.remote):
            return False
        r0 = self.root[h][0]
        return all(self.view[h].find(self.owner(v))[0] == r0 for v in f.vars)

    def activate(self, f):
        if f.active or not self.can_activate(f):
            return False
        f.active = True
        f.msgs = {v: (np.zeros(3), np.zeros((3, 3))) for v in f.vars}
        f.rcav, f.rmu = {}, {}
        f.linearise(self.x_of(f))
        f.t_active = self.t_ns()
        if getattr(f, "ev", None) is not None and f.ev in self.trace:
            self.trace[f.ev].setdefault("t_active", f.t_active)
        return True

    def deactivate(self, f):
        if not f.active:
            return
        f.active = False
        f.msgs = {v: (np.zeros(3), np.zeros((3, 3))) for v in f.vars}
        for v in f.remote:   # tell the owner to drop it
            self.ch.send(f.host, self.owner(v), ("f2v", f.id, v),
                         (np.zeros(3), np.zeros((3, 3)), np.array([self.tag(f.host), 0.0])))

    # --- unary priors (constant messages)
    def set_unary(self, r, v, kind, z, W):
        self.unary[r].setdefault(v, {})[kind] = (np.asarray(z, float), np.asarray(W, float))

    def belief(self, r, v):
        e = np.zeros(3); L = np.zeros((3, 3))
        for z, W in self.unary[r][v].values():
            e += W @ z; L += W
        for f in self.local[r][v]:
            if f.active:
                me, mL = f.msgs[v]; e = e + me; L = L + mL
        for key in self.rx_keys[r].get(v, ()):
            me, mL = self.rx[r][key]; e = e + me; L = L + mL
        return e, L

    # --- reveal own data
    def reveal(self, r, t):
        rob = self.R[r]; KT = self.KT[r]
        a0, a1 = self.cfg["odom_sigma_trans"]; r0, r1 = self.cfg["odom_sigma_rot"]
        while self.nk[r] < len(KT) and KT[self.nk[r]] <= t:
            k = self.nk[r]; v = (r, k)
            if k == 0:
                root, D = self.root[r]
                x = compose(D, rob.pose[rob.kf[0]])
            else:
                z = relative(rob.pose[rob.kf[k - 1]], rob.pose[rob.kf[k]])
                x = compose(self.mu[r][(r, k - 1)], z)
            self.mu[r][v] = x
            self.set_unary(r, v, "weak", x, np.eye(3) / self.cfg["weak_sigma"] ** 2)
            if k == 0 and self.root[r][0] == r:
                self.set_unary(r, v, "gauge", x, np.eye(3) / self.cfg["gauge_sigma"] ** 2)
            if k > 0:
                st = a0 + a1 * float(np.hypot(z[0], z[1])); sr = r0 + r1 * abs(z[2])
                self.add_factor(r, G.Between([(r, k - 1), v], z, np.diag([1 / st**2, 1 / st**2, 1 / sr**2]),
                                             robust_k=self.cfg["huber_k"], kind="odometry"), active=True)
            self.load_prior(r, v)
            self.nk[r] += 1

    def load_prior(self, r, v):
        if self.cfg["loading"] <= 0:
            return
        d = np.zeros(3)
        for f in self.local[r][v]:
            if f.active:
                a = f.vars.index(v); d += np.diag(f._Lam)[3 * a:3 * a + 3]
        for key in self.rx_keys[r].get(v, ()):
            d += np.diag(self.rx[r][key][1])   # what remote factors told v (their own info is not visible here)
        self.set_unary(r, v, "load", self.mu[r][v].copy(), np.diag(self.cfg["loading"] * np.maximum(d, 1e-12)))

    # --- events
    def release(self, t):
        ev = self.c["events"]
        while self.ei < len(ev) and ev[self.ei]["t_avail"] <= t:
            e = ev[self.ei]; self.ei += 1
            getattr(self, "ev_" + e["kind"])(e, t)

    def ev_loop(self, e, t):
        r = e["a"]
        self.add_factor(r, G.Between([(r, e["ka"]), (r, e["kb"])], e["z"], self.W_lidar, robust_k=self.cfg["huber_k"],
                                     kind="lidar_loop"), active=True)
        self.stats["loops"] += 1

    def ev_sight(self, e, t):
        a, b = e["a"], e["b"]
        s0, s1 = self.cfg["sight_sigma"]; s = s0 + s1 * e["rng"]
        f = self.add_factor(a, G.PointInFrame([(a, e["ka"]), (b, e["kb"])], e["z"], np.eye(2) / s**2, e["m_b"],
                                              robust_k=self.cfg["huber_k"]))
        f.ev = e["id"]
        pa = self.R[a].pose[self.R[a].kf[e["ka"]]]
        q_a = pa[:2] + G.rot(pa[2]) @ e["z"]
        self.pending_sight[e["id"]] = {"e": e, "f": f}
        self.trace[e["id"]] = {"kind": "sight", "a": a, "b": b, "t_obs": e["t_obs"], "t_avail": e["t_avail"],
                               "t_sent": t}
        self.ch.send(a, b, ("sreq", e["id"]), np.array([e["kb"], e["t_obs"] / 1e9, q_a[0], q_a[1]]))
        self.stats["sightings"] += 1

    def ev_lm(self, e, t):
        a, lid = e["a"], e["lid"]; v = ("L", lid, a)
        if v not in self.mu[a]:
            x = compose(self.mu[a][(a, e["ka"])], e["z"])
            self.mu[a][v] = x
            self.set_unary(a, v, "weak", x, np.eye(3) / self.cfg["weak_sigma"] ** 2)
        s = self.cfg["landmark_sigma"][0] + self.cfg["landmark_sigma"][1] * e["rng"]
        self.add_factor(a, G.Between([(a, e["ka"]), v], e["z"],
                                     np.diag([1 / s**2, 1 / s**2, 1 / self.cfg["landmark_sigma_rot"]**2]),
                                     robust_k=self.cfg["huber_k"], kind="landmark"), active=True)
        self.lm_own[a][lid].append(compose(self.R[a].pose[self.R[a].kf[e["ka"]]], e["z"]))
        m = B.mean_pose(self.lm_own[a][lid])
        for o in self.names:
            if o != a:
                self.ch.send(a, o, ("lm", lid), np.array([*m, len(self.lm_own[a][lid])]))
        for o in self.names:      # my own evidence with every robot whose mean I already have
            if (o, lid) in self.lm_heard[a]:
                self.lm_evidence(a, o, lid)
                self.lm_tie(a, o, lid)
        self.stats["landmark_obs"] += 1

    def ev_lidar(self, e, t):
        a, b = e["a"], e["b"]
        n = max(1, math.ceil(e["cells"] * self.cfg["submap_bytes_per_cell"] / CM.FLOAT_BYTES))
        pb = self.R[b].pose[self.R[b].kf[e["kb"]]]
        self.ch.send(b, a, ("sub", e["id"]), (np.zeros(n), pb))
        self.trace[e["id"]] = {"kind": "lidar", "a": a, "b": b, "t_avail": e["t_avail"], "t_sent": t,
                               "accepted": e["accepted"], "bytes": CM.FLOAT_BYTES * (n + 3)}
        self.stats["submaps_sent"] += 1

    # --- evidence and merging (at the lower-index robot of a pair)
    def pair(self, x, y):
        return (x, y) if self.idx[x] < self.idx[y] else (y, x)

    def add_pts(self, d, other, q_d, q_o, w=1):
        P = self.ev_pair[(d, other)]
        P["pts"].extend([(np.asarray(q_o, float), np.asarray(q_d, float), True)] * w); P["dirty"] = True

    def lm_evidence(self, me, other, lid):
        d, o = self.pair(me, other)
        if d != me:
            return
        pm = B.mean_pose(self.lm_own[me][lid]); po = self.lm_heard[me][(other, lid)][:3]
        pts = []
        for off in (0.0, 1.0):
            qd = pm[:2] + off * np.array([math.cos(pm[2]), math.sin(pm[2])])
            qo = po[:2] + off * np.array([math.cos(po[2]), math.sin(po[2])])
            pts.extend([(qo, qd, off == 0.0)] * 5)
        P = self.ev_pair[(me, other)]; P["lm"][lid] = pts; P["dirty"] = True

    def lm_tie(self, me, other, lid):
        """Equality factor between my and other's variable of landmark lid (hosted by the lower index)."""
        if self.pair(me, other)[0] != me or (me, other, lid) in self.lm_eq or ("L", lid, me) not in self.mu[me]:
            return
        s, sr = self.cfg["lm_equality_sigma"]
        vo = ("L", lid, other)
        f = self.add_factor(me, G.Between([("L", lid, me), vo], np.zeros(3), np.diag([1 / s**2, 1 / s**2, 1 / sr**2]),
                                          robust_k=self.cfg["huber_k"], kind="landmark_equality"))
        f.guess[vo] = np.asarray(self.lm_heard[me][(other, lid)][:3], float)
        self.lm_eq[(me, other, lid)] = f
        self.activate(f)

    def evaluate_pairs(self, d):
        """Robot d tries to merge with each robot it holds evidence for."""
        for (x, o), P in self.ev_pair.items():
            if x != d or not P["dirty"]:
                continue
            P["dirty"] = False
            if self.view[d].find(d)[0] == self.view[d].find(o)[0]:
                continue
            rows = P["pts"] + [p for pts in P["lm"].values() for p in pts] + P["lidar"]
            if len(rows) < 2:
                continue
            P["evals"] += 1
            rng = np.random.default_rng([self.cfg["seed"], self.idx[d], self.idx[o], len(rows)])
            fit = B.ransac_se2(np.array([r[0] for r in rows]), np.array([r[1] for r in rows]),
                               self.cfg["init_ransac_m"], rng)
            if not fit or fit[2] < self.cfg["min_init_inliers"]:
                continue
            Rm, tt, n = fit
            Bq = np.array([r[1] for r in rows]); Aq = np.array([r[0] for r in rows])
            inl = (np.linalg.norm(Aq @ Rm.T + tt - Bq, axis=1) < self.cfg["init_ransac_m"]) & np.array([r[2] for r in rows])
            # spread of the inlier POSITIONS (sighting points, landmark centres, lidar keyframes) in d's map; the
            # normal-offset points of landmarks and lidar keyframes help the fit but do not count towards it
            spread = float(np.sqrt(((Bq[inl] - Bq[inl].mean(0)) ** 2).sum(1).mean())) if inl.any() else 0.0
            if spread < self.cfg["merge_min_spread_m"]:   # rotation not determined by clustered evidence
                self.stats["merge_rejected_spread"] += 1
                continue
            D = np.array([tt[0], tt[1], math.atan2(Rm[1, 0], Rm[0, 0])])      # o's map -> d's map
            mid = len(self.merges)
            self.merges.append({"id": mid, "decider": d, "from": o, "to": d, "D": D.tolist(), "inliers": int(n),
                                "rows": len(rows), "spread_m": spread, "t_issue": self.t_ns(),
                                "delivered": {d: self.t_ns()}})
            self.learn(d, mid)
            for r in self.names:
                if r != d:
                    self.send_merge(mid, r)

    def learn(self, r, mid):
        """Add a merge to r's set and rebuild r's frames from the whole set in canonical order (issue time, decider
        index, id), so that robots holding the same merges hold identical frames whatever order they arrived in. A
        merge whose robots are already one set at its turn is ignored (by every robot alike)."""
        self.known[r].append(mid)
        self.view[r] = build_view(self.names, [self.merges[i] for i in self.known[r]])

    def send_merge(self, mid, dst):
        m = self.merges[mid]
        self.ch.send(m["decider"], dst, ("merge", mid),
                     np.array([self.idx[m["from"]], self.idx[m["to"]], *m["D"], self.tick]),
                     compare=np.array([self.tick]))
        self.merge_out[(mid, dst)] = self.tick

    def retransmit_merges(self):
        for (mid, dst), last in list(self.merge_out.items()):
            if dst in self.merges[mid]["delivered"]:
                del self.merge_out[(mid, dst)]
            elif self.tick - last >= self.cfg["merge_retx_rounds"]:
                self.send_merge(mid, dst); self.stats["merge_retransmissions"] += 1

    # --- message handling
    def handle(self, src, dst, key, val):
        kind = key[0]
        if kind == "merge":
            mid = key[1]; m = self.merges[mid]
            if dst not in m["delivered"]:
                m["delivered"][dst] = self.t_ns()
                self.learn(dst, mid)
            return True
        if kind == "sreq":                      # at B: reply with my keyframe pose and cube offset
            e = self.c["events"][key[1]]
            b = dst; pb = self.R[b].pose[self.R[b].kf[e["kb"]]]
            self.trace[e["id"]]["t_req_delivered"] = self.t_ns()
            self.ch.send(b, src, ("srep", e["id"]), np.array([*pb, *e["m_b"]]))
            if self.pair(b, src)[0] == b:       # B holds this pair's evidence
                q_b = pb[:2] + G.rot(pb[2]) @ e["m_b"]
                self.add_pts(b, src, q_b, val[2:4])
            return True
        if kind == "srep":                      # at A: the sighting factor can now be linearised
            ps = self.pending_sight.pop(key[1]); e, f = ps["e"], ps["f"]
            a, b = dst, src
            pb = np.asarray(val[:3], float)
            self.trace[e["id"]]["t_rep_delivered"] = self.t_ns()
            f.guess[(b, e["kb"])] = pb
            if self.pair(a, b)[0] == a:
                pa = self.R[a].pose[self.R[a].kf[e["ka"]]]
                self.add_pts(a, b, pa[:2] + G.rot(pa[2]) @ e["z"], pb[:2] + G.rot(pb[2]) @ e["m_b"])
            if e["normal_k"] is not None:
                h = self.add_factor(a, G.YawBetween([(a, e["ka"]), (b, e["kb"])], [0.0], [[1 / self.sigma_heading**2]],
                                                    robust_k=self.cfg["huber_k"], kind="sighting_heading"))
                h.ev, h.normal_k, h.resolved = e["id"], e["normal_k"], False
                h.guess[(b, e["kb"])] = pb
            return True
        if kind == "lm":
            lid = key[1]
            self.lm_heard[dst][(src, lid)] = np.asarray(val, float)
            if self.lm_own[dst].get(lid):
                self.lm_evidence(dst, src, lid)
                self.lm_tie(dst, src, lid)
                f = self.lm_eq.get((dst, src, lid))
                if f is not None:
                    f.guess[("L", lid, src)] = np.asarray(val[:3], float)
            return True
        if kind == "sub":                       # at A: submap of B arrived, match (precomputed) is now known
            e = self.c["events"][key[1]]
            a, b = dst, src
            self.trace[e["id"]]["t_delivered"] = self.t_ns()
            if e["accepted"]:
                self.lid_match[(a, b)].append(e)
                self.update_pcm(a, b, np.asarray(val[1], float))
            return True
        if kind == "v2f":                       # at the factor's host
            f = self.fac[key[1]]; v = key[2]
            if not f.active:
                return True
            D = self.conv(dst, val[2][0])
            if D is None:
                return False
            ce, cL = xf_gauss(val[0], val[1], D)
            f.rcav[v] = (ce, cL); f.rmu[v] = compose(D, val[2][1:4])
            return True
        if kind == "f2v":                       # at the variable's owner
            fid, v = key[1], key[2]
            if val[2][1] == 0.0:                # factor closed
                self.rx[dst].pop((fid, v), None)
                if (fid, v) in self.rx_keys[dst].get(v, []):
                    self.rx_keys[dst][v].remove((fid, v))
                return True
            D = self.conv(dst, val[2][0])
            if D is None or v not in self.mu[dst]:
                return False
            self.rx[dst][(fid, v)] = xf_gauss(val[0], val[1], D)
            self.rx_src[dst][(fid, v)] = src
            ks = self.rx_keys[dst].setdefault(v, [])
            if (fid, v) not in ks:
                ks.append((fid, v))
                f = self.fac[fid]
                if getattr(f, "ev", None) in self.trace:
                    self.trace[f.ev].setdefault("t_first_remote_info", self.t_ns())
            return True
        raise ValueError(key)

    def update_pcm(self, a, b, pb):
        """Largest pairwise-consistent set of the accepted lidar matches so far (batch rule, incremental)."""
        cand = self.lid_match[(a, b)]
        keep = []
        for c in cand:
            s = [d for d in cand if math.hypot(*(d["off"][:2] - c["off"][:2])) <= self.lc["consist_m"]
                 and abs(LID.wrap(d["off"][2] - c["off"][2])) <= math.radians(self.lc["consist_deg"])]
            if len(s) > len(keep):
                keep = s
        used = {d["id"] for d in keep} if len(keep) >= self.lc["min_consistent"] else set()
        P = self.ev_pair[(a, b)]
        P["lidar"] = []
        for d in cand:
            f = self.lid_fac.get(d["id"])
            if d["id"] in used:
                pa = self.R[a].pose[self.R[a].kf[d["ka"]]]; pbk = self.R[b].pose[self.R[b].kf[d["kb"]]]
                qa = compose(pa, d["z"])
                for off in (0.0, 1.0):
                    P["lidar"].append((pbk[:2] + off * np.array([math.cos(pbk[2]), math.sin(pbk[2])]),
                                       qa[:2] + off * np.array([math.cos(qa[2]), math.sin(qa[2])]), off == 0.0))
                if f is None:
                    f = self.add_factor(a, G.Between([(a, d["ka"]), (b, d["kb"])], d["z"], self.W_lidar,
                                                     robust_k=self.cfg["huber_k"], kind="lidar"))
                    f.ev = d["id"]; f.guess[(b, d["kb"])] = pbk
                    self.lid_fac[d["id"]] = f
                    self.trace[d["id"]]["t_consistent"] = self.t_ns()
                f.held = False
            elif f is not None:
                f.held = True; self.deactivate(f)
        P["dirty"] = True

    def deliver(self):
        got = self.ch.deliver()
        for src, dst, key, val in got:
            self.first_rx.setdefault(src, self.tick)
            self.buffer[dst][(src, key)] = val          # keep-last per key; processed in arrival order
        for r in self.names:
            buf = self.buffer[r]
            for k in list(buf):
                if self.handle(k[0], r, k[1], buf[k]):
                    del buf[k]

    # --- frames
    def apply_roots(self):
        """A robot whose view of the frames changed moves what it stores into its new root frame. Each quantity
        moves with its own robot's frame change: own means and priors; for active hosted factors the linearisation
        point, the messages, and the delivered cavities and means of remote variables; delivered factor messages to
        own variables. A factor whose robots moved rigidly together keeps its linearisation (exact); otherwise it
        is relinearised at the moved point."""
        for r in self.names:
            V = self.view[r]
            new = {o: V.find(o) for o in self.names}
            old = self.seen[r]
            if all(new[o][0] == old[o][0] and np.allclose(new[o][1], old[o][1], atol=1e-12) for o in self.names):
                continue
            delta = {o: compose(new[o][1], inverse(old[o][1])) for o in self.names if old[o][0] == old[r][0]}
            self.seen[r] = new
            self.root[r] = new[r]
            dm = delta[r]
            A = _block_A(dm[2], 1)
            for v in self.mu[r]:
                self.mu[r][v] = compose(dm, self.mu[r][v])
            for v, us in self.unary[r].items():
                for k in list(us):
                    if k == "gauge" and new[r][0] != r:
                        del us[k]; continue
                    z, W = us[k]
                    us[k] = (compose(dm, z), A @ W @ A.T)
            for f in self.hosted[r]:
                if not f.active:
                    continue
                ds = [delta.get(self.owner(v)) for v in f.vars]
                if any(d is None for d in ds):
                    self.deactivate(f); continue
                rigid = all(np.allclose(d, ds[0], atol=1e-12) for d in ds)
                if rigid:
                    f._eta, f._Lam = xf_gauss(f._eta, f._Lam, ds[0])
                    f.x0 = xf_stack(f.x0, ds[0])
                else:
                    f.x0 = np.concatenate([compose(d, f.x0[3 * i:3 * i + 3]) for i, d in enumerate(ds)])
                    f.linearise(f.x0); self.relins += 1
                dv = dict(zip(f.vars, ds))
                f.msgs = {v: xf_gauss(*m, dv[v]) for v, m in f.msgs.items()}
                f.rcav = {v: xf_gauss(*m, dv[v]) for v, m in f.rcav.items()}
                f.rmu = {v: compose(dv[v], m) for v, m in f.rmu.items()}
            for key in list(self.rx[r]):
                self.rx[r][key] = xf_gauss(*self.rx[r][key], dm)

    # --- one GBP round
    def gbp_round(self):
        damping, beta = self.cfg["damping"], self.cfg["beta"]
        bel = {r: {v: self.belief(r, v) for v in self.mu[r]} for r in self.names}
        # variable side: cavities of my variables for remote factors
        for r in self.names:
            tg = self.tag(r)
            for v, keys in self.rx_keys[r].items():
                be, bL = bel[r][v]
                for key in keys:
                    me, mL = self.rx[r][key]
                    self.ch.send(r, self.rx_src[r][key], ("v2f", key[0], v),
                                 (be - me, bL - mL, np.array([tg, *self.mu[r][v]])))
        self.deliver()
        for r in self.names:
            tg = self.tag(r)
            for f in self.hosted[r]:
                if not f.active:
                    continue
                if f.remote:
                    x = self.x_of(f)
                    if float(np.abs(x - f.x0).max()) > beta:
                        f.linearise(x); self.relins += 1
                cav, missing = {}, False
                for v in f.vars:
                    if v in f.remote:
                        if v in f.rcav:
                            cav[v] = f.rcav[v]
                        else:
                            cav[v] = (np.zeros(3), np.zeros((3, 3))); missing = True
                    else:
                        be, bL = bel[r][v]; me, mL = f.msgs[v]
                        cav[v] = (be - me, bL - mL)
                old = dict(f.msgs)
                out = f.messages(cav, damping)
                if missing:          # a message to my own variable needs the remote cavity: keep the old one
                    for v in f.vars:
                        if v not in f.remote:
                            f.msgs[v] = old[v]
                for v in f.remote:
                    self.ch.send(r, self.owner(v), ("f2v", f.id, v), (out[v][0], out[v][1], np.array([tg, 1.0])))
        self.deliver()
        for r in self.names:
            for v in self.mu[r]:
                e, L = self.belief(r, v)
                self.mu[r][v] = np.linalg.solve(L, e)
            for f in self.hosted[r]:
                if f.active and not f.remote:
                    x = self.x_of(f)
                    if float(np.abs(x - f.x0).max()) > beta:
                        f.linearise(x); self.relins += 1

    def resolve_headings(self, r):
        for f in self.hosted[r]:
            if f.kind != "sighting_heading" or f.resolved or not self.can_activate(f):
                continue
            x = self.x_of(f)
            yaw, margin = G.resolve_quarter_turn_yaw(f.normal_k, G.wrap(x[5] - x[2]), self.min_margin)
            f.resolved = True
            if yaw is None:
                self.stats["heading_ambiguous"] += 1; f.dropped = True; continue
            f.z = np.array([yaw]); self.stats["heading_accepted"] += 1

    def step(self, t):
        for r in self.names:
            self.reveal(r, t)
        self.release(t)
        self.deliver()
        for r in self.names:
            self.evaluate_pairs(r)
        self.retransmit_merges()
        self.apply_roots()
        for r in self.names:
            self.resolve_headings(r)
            for f in self.hosted[r]:
                if not f.active and not getattr(f, "held", False) and not getattr(f, "dropped", False) and \
                        (f.kind != "sighting_heading" or f.resolved):
                    self.activate(f)
        if self.cfg["loading"] > 0 and self.tick % self.cfg["recenter_ticks"] == 0:
            for r in self.names:
                for v in self.mu[r]:
                    self.load_prior(r, v)
        self.gbp_round()
        self.ch.next_round()

    def snapshot(self):
        t = self.t_ns()
        for r in self.names:
            if self.nk[r] == 0:
                continue
            x = self.mu[r][(r, self.nk[r] - 1)]
            self.snap[r].append((t, self.root[r][0], len(self.view[r].members(r)), self.nk[r] - 1, *map(float, x)))

    def run(self, t_end=None):
        end_data = max(int(self.R[r].t[-1]) for r in self.names)
        t_stop = end_data if t_end is None else min(end_data, t_end)
        every = max(1, round(self.cfg["snapshot_s"] / CM.ROUND_S))
        drain = 0 if t_end is not None else int(self.cfg["drain_s"] / CM.ROUND_S)
        wall = time.perf_counter(); n_drain = 0
        while True:
            t = self.t_ns()
            if t > t_stop:
                if n_drain >= drain or self.ch.settled():
                    break
                n_drain += 1
            self.step(t)
            if self.tick % every == 0:
                self.snapshot()
            if self.tick % 600 == 0:
                self.log(f"[online] t+{(t - self.t0) / 1e9:.0f} s: {sum(len(h) for h in self.hosted.values())} factors, "
                         f"roots {sorted({self.root[r][0] for r in self.names})}, wall {time.perf_counter() - wall:.0f} s")
            self.tick += 1
        self.wall_s = time.perf_counter() - wall
        self.drain_ticks = n_drain
        return self


# ------------------------------------------------------------------ run + outputs
def make_channel(cfg):
    c = cfg["comm"] or {"profile": "C0"}
    return CM.Channel.from_profile(c["profile"], c0_median_bytes=c.get("c0_median_bytes"), seed=c.get("seed", 0),
                                   **{k: c[k] for k in ("cap_fraction", "delay_ms", "loss") if k in c})


def candidates(out_root, robots, cfg, log=print):
    cache = Path(cfg["candidate_cache"]) if cfg.get("candidate_cache") else None
    key = json.dumps({"robots": list(robots), **{k: cfg[k] for k in GRAPH_KEYS if k in cfg}}, sort_keys=True, default=str)
    if cache is not None and cache.is_file():
        with open(cache, "rb") as fh:
            saved = pickle.load(fh)
        if saved["key"] != key:
            raise ValueError(f"{cache} was extracted with different robots or settings")
        return saved["cand"]
    cand = extract(out_root, robots, cfg, log)
    if cache is not None:
        cache.parent.mkdir(parents=True, exist_ok=True)
        tmp = cache.with_suffix(".tmp")
        with open(tmp, "wb") as fh:
            pickle.dump({"key": key, "cand": cand}, fh, protocol=pickle.HIGHEST_PROTOCOL)
        tmp.replace(cache)
    return cand


def run(package, robots, out_root, cfg):
    cfg = {**DEFAULTS, **(cfg or {})}
    assert abs(CM.ROUND_S - 0.1) < 1e-12
    out_root = Path(out_root)
    from pipeline import inputs as _inputs
    _inputs.check_calibration(out_root / "inputs", list(robots) if robots else None)
    cand = candidates(out_root, robots, cfg)
    ch = make_channel(cfg)
    eng = Engine(cand, cfg, ch, log=lambda m: print(m, flush=True))
    t_end = None if cfg["t_end_s"] is None else eng.t0 + int(cfg["t_end_s"] * 1e9)
    eng.run(t_end)
    write(eng, out_root / NAME, cfg)
    return eng


def write(eng, out, cfg):
    out.mkdir(parents=True, exist_ok=True)
    for r in eng.names:
        rob = eng.R[r]; rows = []
        nk = eng.nk[r]
        for i in range(len(rob.t)):
            k = min(rob.kf_of(i), nk - 1)
            if k < 0:
                continue
            p = compose(eng.mu[r][(r, k)], relative(rob.pose[rob.kf[k]], rob.pose[i]))
            rows.append((int(rob.t[i]), p[0], p[1], 0.0, 0.0, 0.0, math.sin(p[2] / 2), math.cos(p[2] / 2)))
        tum.write(out / r, rows, {"algorithm": getattr(eng, "NAME", NAME), "robot": r, "frame": rob.meta["frame"], "up_axis": [0, 0, 1],
                                  "forward_axis": [1, 0, 0], "metric": True, "planar": True, "front_end": cfg["front_end"],
                                  "root_frame": eng.root[r][0],
                                  "source": getattr(eng, "SOURCE", "online causal GBP (pipeline.fleet.online), final keyframe means")})
    (out / "causal").mkdir(exist_ok=True)
    for r in eng.names:
        with open(out / "causal" / f"{r}.csv", "w") as fh:
            fh.write("t_ns,root,component_size,keyframe,x,y,yaw\n")
            for row in eng.snap[r]:
                fh.write(",".join(str(v) for v in row) + "\n")
    with open(out / "events.jsonl", "w") as fh:
        for i in sorted(eng.trace):
            fh.write(json.dumps({"id": i, **eng.trace[i]}) + "\n")
    (out / "merges.json").write_text(json.dumps(eng.merges, indent=1) + "\n")
    kinds = defaultdict(int); active = defaultdict(int)
    for f in eng.fac.values():
        kinds[f.kind] += 1; active[f.kind] += bool(f.active)
    comps = sorted({tuple(sorted(eng.view[r].members(r), key=eng.idx.get)) for r in eng.names}, key=len, reverse=True)
    fleet = {"robots": eng.names, "front_end": cfg["front_end"], "ticks": eng.tick, "drain_ticks": eng.drain_ticks,
             "wall_s": round(eng.wall_s, 1), "relinearisations": eng.relins, "factors": dict(kinds),
             "factors_active_at_end": dict(active), "counts": dict(eng.stats),
             "components_by_robot_view": {r: eng.view[r].members(r) for r in eng.names},
             "components": [list(c) for c in comps], "merges": len(eng.merges),
             "comm": eng.ch.stats(), "lidar": eng.c["lidar_report"], "sighting_pairs": eng.c["per_pair"],
             "landmark_detections_rejected": eng.c["lm_rejected"],
             "settings": {k: cfg[k] for k in DEFAULTS if k not in ("candidate_cache",)}}
    (out / "fleet.json").write_text(json.dumps(fleet, indent=1, default=float) + "\n")


if __name__ == "__main__":
    import argparse
    ap = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    ap.add_argument("results", help="results dir with <front_end>/<robot>/ and inputs/<robot>/")
    ap.add_argument("--robots", nargs="+", required=True)
    ap.add_argument("--cfg", default="{}", help="JSON overrides")
    a = ap.parse_args()
    run(None, a.robots, Path(a.results), json.loads(a.cfg))
