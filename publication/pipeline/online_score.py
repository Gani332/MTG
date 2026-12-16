"""online_score.py: score an online (causal) S6 replay (pipeline.fleet.online) against MoCap.

Ground truth enters here only. The engine never reads it.

Predeclared rule (fixed before any online result was looked at, 9 Dec 2026)
  Placement error of robot B as seen by robot A at snapshot time t (both robots reporting the same root frame):
    * Fit an SE(2) transform from A's own causal snapshots to A's MoCap sensor positions, using the snapshots of the
      last ALIGN_S seconds that A reported in that same root frame. At least ALIGN_MIN samples spanning ALIGN_MIN_EXTENT_M.
    * Carry B's estimate at t through that transform; the error is its distance to B's MoCap sensor position at t.
    * No heading or calibration constant is involved: the fit absorbs them.
  Correct merge: the placement error <= CORRECT_M, in both directions (A sees B and B sees A).
  Time to first correct merge (pair): the first snapshot at which the merge is correct. Pairs never correct are
    reported as such, through the end of the run.
  Shared-frame coverage at t: the fraction of robot pairs correctly merged at t, and the largest set of robots whose
    pairs are all correctly merged.
Final accuracy: the final trajectories (<robot>/trajectory.tum), with evaluate.main per robot and evaluate.team per
final component, exactly as batch.
Closure delay: per inter-robot constraint, from observation (or availability) to activation at its host and to the
  first delivery of its information to the remote robot. Loss = never activated or never delivered by the end.
"""
import csv
import json
import math
import sys
from collections import defaultdict
from pathlib import Path

import numpy as np

from pipeline import evaluate

ALIGN_S, ALIGN_MIN, ALIGN_MIN_EXTENT_M = 30.0, 10, 0.5
CORRECT_M = 0.5


def load_snapshots(d):
    out = {}
    for f in sorted((d / "causal").glob("*.csv")):
        rows = list(csv.DictReader(open(f)))
        out[f.stem] = {"t": np.array([int(r["t_ns"]) for r in rows], np.int64), "root": [r["root"] for r in rows],
                       "size": np.array([int(r["component_size"]) for r in rows]),
                       "xy": np.array([[float(r["x"]), float(r["y"])] for r in rows]).reshape(-1, 2)}
    return out


def truth_xy(truth, reg, robot, frame="camera"):
    tg, gxy, gyaw = evaluate.load_truth(truth, robot)
    dx, dy = reg["robots"][robot]["lever_arm_from_pivot_m"][frame]
    return tg, gxy + np.stack([np.cos(gyaw) * dx - np.sin(gyaw) * dy, np.sin(gyaw) * dx + np.cos(gyaw) * dy], 1)


def gt_at(tg, gxy, t, tol_ns=250_000_000):
    i = int(np.clip(np.searchsorted(tg, t), 1, len(tg) - 1))
    j = i - 1 if abs(tg[i - 1] - t) <= abs(tg[i] - t) else i
    return gxy[j] if abs(tg[j] - t) <= tol_ns else None


def placement(S, G, a, b, k):
    """Error of b's estimate at snapshot k as placed by a's own SE(2) alignment, or None if a cannot be aligned."""
    sa, sb = S[a], S[b]
    t = sa["t"][k]
    if sa["root"][k] != sb["root"][k]:
        return None
    lo = t - int(ALIGN_S * 1e9)
    idx = [i for i in range(k + 1) if sa["t"][i] >= lo and sa["root"][i] == sa["root"][k]]
    A, Bt = [], []
    for i in idx:
        g = gt_at(*G[a], sa["t"][i])
        if g is not None:
            A.append(sa["xy"][i]); Bt.append(g)
    if len(A) < ALIGN_MIN:
        return None
    A, Bt = np.array(A), np.array(Bt)
    if np.ptp(A, 0).max() < ALIGN_MIN_EXTENT_M:
        return None
    _, Rm, tt = evaluate.umeyama2(A, Bt, False)
    gb = gt_at(*G[b], t)
    if gb is None:
        return None
    return float(np.linalg.norm(Rm @ sb["xy"][k] + tt - gb))


def score(d, truth, registry, out=None):
    d, truth = Path(d), Path(truth)
    reg = json.loads(Path(registry).read_text())
    fleet = json.loads((d / "fleet.json").read_text())
    names = fleet["robots"]
    S = load_snapshots(d)
    G = {r: truth_xy(truth, reg, r) for r in names}
    n = min(len(S[r]["t"]) for r in names)
    for r in names:                 # snapshots are taken on the same ticks for every robot that has started
        S[r] = {k: v[-n:] for k, v in S[r].items()}
    t0 = int(S[names[0]]["t"][0])
    pairs = [(a, b) for i, a in enumerate(names) for b in names[i + 1:]]
    first, timeline = {}, []
    for k in range(n):
        ok = {}
        for a, b in pairs:
            e1, e2 = placement(S, G, a, b, k), placement(S, G, b, a, k)
            ok[(a, b)] = e1 is not None and e2 is not None and max(e1, e2) <= CORRECT_M
            if ok[(a, b)] and (a, b) not in first:
                first[(a, b)] = {"t_s": (S[a]["t"][k] - t0) / 1e9, "error_m": [e1, e2]}
        adj = defaultdict(set)
        for (a, b), v in ok.items():
            if v:
                adj[a].add(b); adj[b].add(a)
        best = max((1 + len(adj[r]) for r in names), default=1)    # star bound; exact clique below
        clique = _largest_clique(names, adj)
        timeline.append({"t_s": (S[names[0]]["t"][k] - t0) / 1e9, "correct_pair_frac": sum(ok.values()) / len(pairs),
                         "largest_correct_set": len(clique), "same_root_pairs": sum(S[a]["root"][k] == S[b]["root"][k]
                                                                                    for a, b in pairs)})
    # final accuracy, as batch
    final = {}
    for r in names:
        try:
            h = evaluate.main([str(d / r), str(truth), str(registry)])["headline"]
            final[r] = {"ate_rmse_m": h["ate_rmse_m"], "rpe_1s_m": h["rpe_1s_m"], "rpe_1s_deg": h["rpe_1s_deg"]}
        except (Exception, SystemExit) as e:  # noqa: BLE001
            final[r] = f"failed: {e}"
    teams = {}
    for comp in fleet["components"]:
        if len(comp) > 1:
            tr = evaluate.team([d / g for g in comp], truth, registry, d / ("team_" + "_".join(comp)))
            teams["+".join(comp)] = tr["team_score"].get("planar_ate_rmse_m")
    # closures
    ev = [json.loads(l) for l in open(d / "events.jsonl")]
    clo = defaultdict(lambda: {"n": 0, "activated": 0, "remote_delivered": 0, "delay_active_s": [], "delay_remote_s": []})
    for e in ev:
        if e["kind"] == "lidar" and not e.get("accepted"):
            continue
        c = clo[e["kind"]]; c["n"] += 1
        start = e.get("t_obs", e["t_avail"])
        if "t_active" in e:
            c["activated"] += 1; c["delay_active_s"].append((e["t_active"] - start) / 1e9)
        if "t_first_remote_info" in e:
            c["remote_delivered"] += 1; c["delay_remote_s"].append((e["t_first_remote_info"] - start) / 1e9)
    closures = {k: {"n": v["n"], "activated": v["activated"], "remote_delivered": v["remote_delivered"],
                    "delay_active_s_median": float(np.median(v["delay_active_s"])) if v["delay_active_s"] else None,
                    "delay_remote_s_median": float(np.median(v["delay_remote_s"])) if v["delay_remote_s"] else None}
                for k, v in clo.items()}
    res = {"rule": {"align_s": ALIGN_S, "align_min": ALIGN_MIN, "align_min_extent_m": ALIGN_MIN_EXTENT_M,
                    "correct_m": CORRECT_M},
           "first_correct_merge_s": {f"{a}-{b}": first.get((a, b)) for a, b in pairs},
           "pairs_never_correct": [f"{a}-{b}" for a, b in pairs if (a, b) not in first],
           # last snapshot with ground truth for every robot (the drain runs past the recording, where nothing scores)
           "coverage_end": next((x for k, x in reversed(list(enumerate(timeline)))
                                 if all(S[r]["t"][k] <= G[r][0][-1] for r in names)), None),
           "timeline": timeline,
           "final_per_robot": final, "final_team_ate_m": teams, "closures": closures,
           "comm": {k: fleet["comm"][k] for k in ("profile", "bytes_total", "median_bytes_per_link_round",
                                                  "delivered_age_rounds", "counts", "messages_lost", "rounds")},
           "time_basis": "simulated link time (1 round = 100 ms); wall time of the replay in fleet.json wall_s",
           "merges": fleet["merges"], "wall_s": fleet["wall_s"]}
    (Path(out) if out else d / "online_score.json").write_text(json.dumps(res, indent=1, default=float) + "\n")
    return res


def _largest_clique(names, adj):
    best = []

    def grow(cur, cand):
        nonlocal best
        if len(cur) > len(best):
            best = list(cur)
        for i, v in enumerate(cand):
            if len(cur) + len(cand) - i <= len(best):
                return
            grow(cur + [v], [w for w in cand[i + 1:] if w in adj[v]])
    grow([], list(names))
    return best


if __name__ == "__main__":
    r = score(sys.argv[1], sys.argv[2], sys.argv[3])
    print(json.dumps({k: r[k] for k in ("first_correct_merge_s", "pairs_never_correct", "coverage_end",
                                        "final_team_ate_m", "closures", "merges", "wall_s")}, indent=1, default=float))
