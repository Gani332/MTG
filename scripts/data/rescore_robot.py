#!/usr/bin/env python3
"""Re-score one robot's existing results against a corrected truth, without rerunning any SLAM method.

    python3 scripts/data/rescore_robot.py RESULTS_DIR TRUTH_DIR REGISTRY ROBOT

Walks RESULTS_DIR (up to 3 levels) for method directories holding ROBOT/trajectory.tum and re-runs
pipeline.evaluate.main on each (same call as pipeline.run). For every directory with a fleet.json, re-scores the team
groups that contain ROBOT with pipeline.evaluate.team. Then patches the matching rows of every summary.json found
(algorithm + robot, or algorithm + team) and rewrites its summary.md with pipeline.run's table format. The previous
summary.json is kept as summary_before_rescore_<ROBOT>.json. Writes rescore_<ROBOT>.json (old -> new ATE per entry).
"""
import json
import shutil
import sys
from pathlib import Path

PUB = Path(__file__).resolve().parents[2] / "publication"
sys.path.insert(0, str(PUB))
from pipeline import evaluate  # noqa: E402


def md(rows):
    f = lambda v, s=".3f": "—" if v is None else format(v, s)
    out = ["| algorithm | robot | status | ATE (m) | coverage | RPE 1 s (m / °) | path ratio | yaw ratio |",
           "|---|---|---|---|---|---|---|---|"]
    for x in rows:
        h = x.get("headline", {})
        out.append(f"| {x['algorithm']} | {x['robot']} | {x['status']} | {f(h.get('ate_rmse_m'))} | "
                   f"{f(h.get('coverage'), '.0%')} | {f(h.get('rpe_1s_m'))} / {f(h.get('rpe_1s_deg'), '.2f')} | "
                   f"{f(x.get('path_ratio'))} | {f(x.get('yaw_ratio'))} |")
    return "\n".join(out) + "\n"


def main():
    results, truth, registry, robot = Path(sys.argv[1]), Path(sys.argv[2]), Path(sys.argv[3]), sys.argv[4]
    new = {}                                   # (algorithm, robot-or-team) -> row fields
    for traj in sorted(results.glob(f"*/{robot}/trajectory.tum")) + sorted(results.glob(f"*/*/{robot}/trajectory.tum")):
        job = traj.parent; alg = job.parent.name
        try:
            res = evaluate.main([str(job), str(truth), str(registry)])
            new[(alg, robot)] = {"status": "ok", "headline": res["headline"],
                                 "path_ratio": res["alignment"].get("path_length_m", {}).get("ratio"),
                                 "yaw_ratio": res["alignment"].get("total_yaw_deg", {}).get("ratio")}
        except Exception as e:
            new[(alg, robot)] = {"status": "FAILED", "error": f"{type(e).__name__}: {e}"}
    for fj in sorted(results.glob("*/fleet.json")) + sorted(results.glob("*/*/fleet.json")):
        cdir = fj.parent
        for group in json.loads(fj.read_text()).get("shared_frame_groups", []):
            if robot not in group:
                continue
            key = (cdir.name, "team:" + "+".join(group))
            try:
                res = evaluate.team([cdir / g for g in group], truth, registry, cdir / ("team_" + "_".join(group)))
                ts = res["team_score"]
                new[key] = {"status": "ok", "headline": {"ate_rmse_m": ts.get("planar_ate_rmse_m"),
                                                         "coverage": ts.get("sample_coverage")}, "team": res["per_robot"]}
            except Exception as e:
                new[key] = {"status": "FAILED", "error": f"{type(e).__name__}: {e}"}
    changes = []
    for sj in sorted(results.glob("summary.json")) + sorted(results.glob("*/summary.json")):
        rows = json.loads(sj.read_text()); hit = False
        for x in rows:
            k = (x.get("algorithm"), x.get("robot"))
            if k in new:
                old = (x.get("headline") or {}).get("ate_rmse_m")
                x.update(new[k]); hit = True
                changes.append({"summary": str(sj), "algorithm": k[0], "robot": k[1], "ate_old_m": old,
                                "ate_new_m": (new[k].get("headline") or {}).get("ate_rmse_m"), "status": new[k]["status"]})
        if hit:
            keep = sj.with_name(f"summary_before_rescore_{robot}.json")
            if not keep.exists():
                shutil.copy2(sj, keep)
            sj.write_text(json.dumps(rows, indent=1) + "\n"); sj.with_name("summary.md").write_text(md(rows))
    (results / f"rescore_{robot}.json").write_text(json.dumps({"truth": str(truth), "evaluated": len(new),
                                                               "changes": changes}, indent=1) + "\n")
    for c in changes:
        o, n = c["ate_old_m"], c["ate_new_m"]
        print(f"{c['algorithm']:32s} {c['robot']:40s} {'—' if o is None else f'{o:.3f}':>7s} -> "
              f"{'—' if n is None else f'{n:.3f}':>7s}  {c['status']}")
    print(f"{len(new)} entries re-evaluated, {len(changes)} summary rows patched")


if __name__ == "__main__":
    main()
