"""link_check.py: score every inter-robot edge of a frozen fleet graph against the MoCap reference.

    python3 -m pipeline.link_check <method_out_dir>/graph.json --truth <truth_dir> [--registry robots.json]
                                   [--tol 0.10,5 --tol 0.20,10 --tol 0.30,15] [--out link_check.json]

For each inter-robot factor (robot-cube sighting, sighting heading, lidar scan match) the measurement is compared
with the same quantity computed from OptiTrack at the two keyframe times: each robot's sensor pose = floor-frame
pivot pose moved by that sensor's registry lever arm, exactly as evaluate.py does. An edge is correct when its
translation error and its yaw error are both within a tolerance pair. Several pairs are reported so the choice can
be judged (sensitivity); the headline tolerance is the first. Edges are reported twice: all edges the front end
proposed, and the ones the back end kept (final Huber weight > 0.5), giving recall-side and precision-side numbers.

MoCap is read only here, after the solve; no method sees this output."""
import argparse
import json
import math
from collections import defaultdict
from pathlib import Path

import numpy as np

from pipeline import evaluate

INTER = ("sighting", "sighting_heading", "lidar")
KEEP_WEIGHT = 0.5


def wrap(a):
    return (a + math.pi) % (2 * math.pi) - math.pi


def rel(a, b):
    c, s = math.cos(a[2]), math.sin(a[2])
    d = b[:2] - a[:2]
    return np.array([c * d[0] + s * d[1], -s * d[0] + c * d[1], wrap(b[2] - a[2])])


def truth_sensor(truth_dir, robot, lever):
    t, xy, yaw = evaluate.load_truth(truth_dir, robot)
    dx, dy = lever
    c, s = np.cos(yaw), np.sin(yaw)
    return t, xy + np.stack([c * dx - s * dy, s * dx + c * dy], 1), np.unwrap(yaw)


def pose_at(tr, t_ns, tol_ns):
    t, xy, yaw = tr
    i = int(np.searchsorted(t, t_ns))
    if i == 0 or i >= len(t) or t[i] - t[i - 1] > tol_ns:
        return None
    w = (t_ns - t[i - 1]) / (t[i] - t[i - 1])
    return np.array([*(xy[i - 1] + w * (xy[i] - xy[i - 1])), yaw[i - 1] + w * (yaw[i] - yaw[i - 1])])


def edge_error(f, pa, pb):
    """(translation error m or None, yaw error rad or None) of factor f given truth sensor poses pa, pb."""
    true_rel = rel(pa, pb)
    z = np.asarray(f["z"], float)
    if f["type"] == "PointInFrame":
        m = np.asarray(f["offset_in_second"], float)
        c, s = math.cos(true_rel[2]), math.sin(true_rel[2])
        pred = true_rel[:2] + np.array([c * m[0] - s * m[1], s * m[0] + c * m[1]])
        return float(np.linalg.norm(z[:2] - pred)), None
    if f["type"] == "YawBetween":
        return None, abs(wrap(z[0] - true_rel[2]))
    return float(np.linalg.norm(z[:2] - true_rel[:2])), abs(wrap(z[2] - true_rel[2]))


def check(graph, truth_dir, registry, tols, gap_ns=200_000_000):
    reg = json.loads(Path(registry).read_text())["robots"]
    tstamp = {tuple(v["id"]): v.get("t_ns") for v in graph["variables"] if isinstance(v["id"], list)}
    truth = {}
    for r in graph["robots"]:
        try:
            truth[r] = truth_sensor(truth_dir, r, evaluate.reference_arms(reg, r, truth_dir)[graph["frame"][r]])
        except SystemExit:
            truth[r] = None
    rows = []
    for f in graph["factors"]:
        if f["kind"] not in INTER:
            continue
        va, vb = (tuple(v) for v in f["vars"])
        a, b = va[0], vb[0]
        ta, tb = tstamp.get(va), tstamp.get(vb)
        pa = truth[a] is not None and ta is not None and pose_at(truth[a], ta, gap_ns)
        pb = truth[b] is not None and tb is not None and pose_at(truth[b], tb, gap_ns)
        row = {"kind": f["kind"], "pair": "-".join(sorted((a, b))), "kept": f["weight"] > KEEP_WEIGHT,
               "weight": f["weight"], "t_ns": [ta, tb]}
        if pa is None or pb is None or pa is False or pb is False:
            row["scorable"] = False
        else:
            et, ey = edge_error(f, pa, pb)
            row.update(scorable=True, err_m=et, err_deg=None if ey is None else math.degrees(ey))
        rows.append(row)

    def ok(r, tm, td):
        return (r["err_m"] is None or r["err_m"] <= tm) and (r["err_deg"] is None or r["err_deg"] <= td)

    def summarise(sel):
        sc = [r for r in sel if r["scorable"]]
        out = {"edges": len(sel), "scorable": len(sc)}
        em = [r["err_m"] for r in sc if r["err_m"] is not None]
        ed = [r["err_deg"] for r in sc if r["err_deg"] is not None]
        if em:
            out["err_m_median"] = float(np.median(em)); out["err_m_p90"] = float(np.percentile(em, 90))
        if ed:
            out["err_deg_median"] = float(np.median(ed)); out["err_deg_p90"] = float(np.percentile(ed, 90))
        for tm, td in tols:
            n = sum(ok(r, tm, td) for r in sc)
            out[f"correct@{tm:g}m_{td:g}deg"] = {"correct": n, "of": len(sc), "fraction": n / len(sc) if sc else None}
        return out

    report = {"tolerances": [{"m": tm, "deg": td} for tm, td in tols], "headline_tolerance": {"m": tols[0][0], "deg": tols[0][1]},
              "keep_weight": KEEP_WEIGHT, "by_kind": {}, "by_pair": {}}
    for kind in INTER:
        sel = [r for r in rows if r["kind"] == kind]
        if sel:
            report["by_kind"][kind] = {"proposed": summarise(sel), "kept": summarise([r for r in sel if r["kept"]])}
    pairs = defaultdict(list)
    for r in rows:
        pairs[r["pair"]].append(r)
    for p, sel in sorted(pairs.items()):
        report["by_pair"][p] = {"proposed": summarise(sel), "kept": summarise([r for r in sel if r["kept"]])}
    # connectivity from kept edges that are correct at the headline tolerance vs all kept edges
    tm, td = tols[0]
    report["pairs_linked"] = {"by_kept_edges": sorted(p for p, s in pairs.items() if any(r["kept"] for r in s)),
                              "by_correct_kept_edges": sorted(p for p, s in pairs.items()
                                                              if any(r["kept"] and r["scorable"] and ok(r, tm, td) for r in s))}
    n = len(graph["robots"])
    report["pairs_possible"] = n * (n - 1) // 2
    report["edges"] = rows
    return report


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("graph", type=Path)
    ap.add_argument("--truth", type=Path, required=True)
    ap.add_argument("--registry", type=Path, default=Path(__file__).resolve().parent / "robots.json")
    ap.add_argument("--tol", action="append", default=None, help="translation_m,yaw_deg (repeatable; first = headline)")
    ap.add_argument("--out", type=Path)
    a = ap.parse_args(argv)
    tols = [tuple(float(x) for x in s.split(",")) for s in (a.tol or ["0.10,5", "0.20,10", "0.30,15"])]
    rep = check(json.loads(a.graph.read_text()), a.truth, a.registry, tols)
    out = a.out or a.graph.with_name("link_check.json")
    out.write_text(json.dumps(rep, indent=1) + "\n")
    tm, td = tols[0]
    key = f"correct@{tm:g}m_{td:g}deg"
    for kind, s in rep["by_kind"].items():
        for sub in ("proposed", "kept"):
            c = s[sub].get(key) or {}
            print(f"{kind:17s} {sub:8s} edges {s[sub]['edges']:5d} scorable {s[sub]['scorable']:5d} "
                  f"correct {c.get('correct', 0)}/{c.get('of', 0)}  median {s[sub].get('err_m_median', float('nan')):.3f} m "
                  f"{s[sub].get('err_deg_median', float('nan')):.1f} deg")
    print(f"pairs linked by kept edges {len(rep['pairs_linked']['by_kept_edges'])}, by correct kept edges "
          f"{len(rep['pairs_linked']['by_correct_kept_edges'])}, of {rep['pairs_possible']} -> {out}")


if __name__ == "__main__":
    main()
