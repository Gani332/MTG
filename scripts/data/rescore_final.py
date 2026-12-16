#!/usr/bin/env python3
"""Re-score every existing per-robot trajectory of one recording with the frozen scorer, truth and registry of the
final run, without rerunning any SLAM method and without touching the existing scores.

    [PUB=<frozen tree>/publication] python3 scripts/data/rescore_final.py RESULTS_DIR TRUTH_DIR REGISTRY [OUT_JSON]

Finds <method>/<agvNNN>/trajectory.tum up to two levels below RESULTS_DIR (robot folders named exactly agvNNN, so
kept copies such as agv101_stale_d12 are skipped) and runs pipeline.evaluate.main on each, the same call pipeline.run
makes, writing into <job>/eval_final/ (the original <job>/eval/ is left as it was). OUT_JSON (default
RESULTS_DIR/rescore_final.json) lists per entry: method, robot, the previous headline ATE (eval/result.json, if any),
the new headline, coverage, and an error string when scoring fails.
"""
import json
import re
import sys
from pathlib import Path

import os

PUB = Path(os.environ.get("PUB") or Path(__file__).resolve().parents[2] / "publication")   # PUB=<frozen tree>/publication
sys.path.insert(0, str(PUB))
from pipeline import evaluate  # noqa: E402

ROBOT = re.compile(r"^agv\d+$")
SKIP = set(os.environ.get("SKIP", "").split())   # method folders to leave out, e.g. SKIP="slam_toolbox"


def headline(path):
    try:
        return json.loads(path.read_text()).get("headline", {})
    except (OSError, ValueError):
        return {}


def main():
    results, truth, registry = Path(sys.argv[1]), Path(sys.argv[2]), Path(sys.argv[3])
    out = Path(sys.argv[4]) if len(sys.argv) > 4 else results / "rescore_final.json"
    trajs = sorted(results.glob("*/*/trajectory.tum")) + sorted(results.glob("*/*/*/trajectory.tum"))
    rows = []
    for traj in trajs:
        job = traj.parent
        if not ROBOT.match(job.name) or "truth" in job.parts or "inputs" in job.parts:
            continue
        method = str(job.parent.relative_to(results))
        if method.split("/")[0] in SKIP:
            continue
        row = {"method": method, "robot": job.name,
               "ate_before_m": headline(job / "eval" / "result.json").get("ate_rmse_m")}
        try:
            res = evaluate.main([str(job), str(truth), str(registry), "--out", str(job / "eval_final")])
            h = res.get("headline", {})
            row.update(ate_m=h.get("ate_rmse_m"), coverage=h.get("coverage"), rpe_1s_m=h.get("rpe_1s_m"),
                       rpe_1s_deg=h.get("rpe_1s_deg"))
        except Exception as e:  # reported per entry, never fatal for the rest
            row["error"] = f"{type(e).__name__}: {e}"[:300]
        rows.append(row)
        b, a = row.get("ate_before_m"), row.get("ate_m")
        print(f"{method:24s} {job.name:7s} before {b if b is None else round(b, 4)} -> "
              f"{a if a is None else round(a, 4)} {row.get('error', '')}", flush=True)
    out.write_text(json.dumps({"results": str(results), "truth": str(truth), "registry": str(registry),
                               "entries": rows}, indent=1) + "\n")
    print(f"{len(rows)} entries -> {out}")


if __name__ == "__main__":
    main()
