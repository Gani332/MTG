#!/usr/bin/env python3
"""Check robot-tag range measurements against MoCap: tag-size (PnP) range vs registered-depth range.

For every robot-tag detection in a run's shared inputs (pipeline.inputs, AprilTag format >= 2, which stores both
ranges), the true distance from the observing camera to the observed robot's tag cube centre is taken from MoCap
(pivot + camera lever arm for the observer; the cube centre is the observed robot's pivot). Evaluation only: nothing
here feeds any SLAM method.

  python3 -m pipeline.experiments.tag_range_check <run_out> [--max-dt-ms 30] [--out <dir>]
Writes <out>/tag_range_check.json and .md (default <run_out>/tag_range_check/): per detection the two ranges and the
truth, and summary statistics (ratio to truth: median, spread, share within 5 %) overall and by range bin.
"""
import argparse
import json
import math
import sys
from pathlib import Path

import numpy as np

PUB = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(PUB))
from pipeline import evaluate as E  # noqa: E402


def truth_at(T, robot, t_ns, max_dt_ns):
    tg, xy, yaw = T[robot]
    i = int(np.clip(np.searchsorted(tg, t_ns), 1, len(tg) - 1))
    j = i if abs(tg[i] - t_ns) < abs(tg[i - 1] - t_ns) else i - 1
    return (xy[j], yaw[j]) if abs(tg[j] - t_ns) <= max_dt_ns else (None, None)


def stats(r):
    r = np.asarray(r, float)
    if not len(r):
        return None
    return {"n": int(len(r)), "median": float(np.median(r)), "p10": float(np.percentile(r, 10)),
            "p90": float(np.percentile(r, 90)), "mad": float(np.median(np.abs(r - np.median(r)))),
            "within_5pct": float(np.mean(np.abs(r - 1) <= 0.05))}


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__.split("\n")[0])
    ap.add_argument("run_out"); ap.add_argument("--max-dt-ms", type=float, default=30.0); ap.add_argument("--out")
    ap.add_argument("--registry", default=str(PUB / "pipeline" / "robots.json"))
    a = ap.parse_args(argv)
    run = Path(a.run_out); out = Path(a.out) if a.out else run / "tag_range_check"; out.mkdir(parents=True, exist_ok=True)
    reg = json.loads(Path(a.registry).read_text())["robots"]
    w0, w1 = E.window(run / "truth")
    robots = sorted(p.name for p in (run / "inputs").iterdir() if (p / "apriltags.jsonl").is_file())
    T = {}
    for r in robots:
        try:
            T[r] = E.load_truth(run / "truth", r)
        except SystemExit:
            pass
    rows = []
    for a_ in robots:
        if a_ not in T:
            continue
        lev = np.asarray(reg.get(a_, {}).get("lever_arm_from_pivot_m", {}).get("camera", [0.047, 0.0]), float)
        for line in open(run / "inputs" / a_ / "apriltags.jsonl"):
            row = json.loads(line); t = row["host_stamp_ns"]
            if not (w0 <= t <= w1):
                continue
            for d in row["detections"]:
                p = d.get("pose") or {}
                b = f"agv{d['id']}"
                if p.get("landmark") or "range_tag_size_m" not in p or b not in T or b == a_:
                    continue
                pa, ya = truth_at(T, a_, t, a.max_dt_ms * 1e6); pb, _ = truth_at(T, b, t, a.max_dt_ms * 1e6)
                if pa is None or pb is None:
                    continue
                cam = pa + np.array([math.cos(ya) * lev[0] - math.sin(ya) * lev[1], math.sin(ya) * lev[0] + math.cos(ya) * lev[1]])
                true_cube = float(np.linalg.norm(pb - cam))          # planar distance camera -> cube centre
                # measured: face range scaled to the cube centre along the measured ray (planar part)
                tc = np.asarray(p["t_cam_m"], float); cc = np.asarray(p["cube_centre_cam_m"], float)
                planar = lambda v: math.hypot(v[0], v[2])           # optical frame: x lateral, z forward
                meas_depth = planar(cc)
                k = p["range_tag_size_m"] / max(p["range_m"], 1e-9)  # tag-size range / chosen range
                meas_size = planar(cc - (1 - k) * tc) if p.get("range_source") == "depth" else planar(cc)
                rows.append({"observer": a_, "observed": b, "t_ns": int(t), "true_m": true_cube,
                             "tag_size_m": meas_size, "depth_m": meas_depth if p.get("range_source") == "depth" else None,
                             "range_source": p.get("range_source"), "reproj_px": p.get("reproj_px"),
                             "tag_px": float(np.ptp(np.asarray(d["corners_px"], float)[:, 0]))})
    size_r = [r["tag_size_m"] / r["true_m"] for r in rows]
    depth_r = [r["depth_m"] / r["true_m"] for r in rows if r["depth_m"] is not None]
    bins = {}
    for lo, hi in ((0, 1.5), (1.5, 2.5), (2.5, 3.5), (3.5, 10)):
        sel = [r for r in rows if lo <= r["true_m"] < hi]
        bins[f"{lo}-{hi} m"] = {"tag_size": stats([r["tag_size_m"] / r["true_m"] for r in sel]),
                                "depth": stats([r["depth_m"] / r["true_m"] for r in sel if r["depth_m"] is not None])}
    res = {"run": str(run), "detections": len(rows), "with_depth": len(depth_r),
           "tag_size_ratio": stats(size_r), "depth_ratio": stats(depth_r), "by_true_range": bins,
           "note": "ratio = measured planar camera->cube-centre distance / MoCap; evaluation only"}
    (out / "tag_range_check.json").write_text(json.dumps({**res, "rows": rows}, indent=1) + "\n")
    f = lambda s: "—" if not s else f"{s['median']:.3f} (p10–p90 {s['p10']:.3f}–{s['p90']:.3f}, {s['within_5pct']:.0%} within 5 %, n={s['n']})"
    md = [f"# Tag range check: {run.name}", "", f"{len(rows)} robot-tag detections with MoCap; {len(depth_r)} with depth range.", "",
          "| | Ratio to MoCap: median (p10–p90, share within 5 %) |", "|---|---|",
          f"| Tag-size range | {f(res['tag_size_ratio'])} |", f"| Depth range | {f(res['depth_ratio'])} |", "",
          "| True range | Tag size | Depth |", "|---|---|---|"]
    md += [f"| {k} | {f(v['tag_size'])} | {f(v['depth'])} |" for k, v in bins.items()]
    (out / "tag_range_check.md").write_text("\n".join(md) + "\n")
    print("\n".join(md))
    return res


if __name__ == "__main__":
    main()
