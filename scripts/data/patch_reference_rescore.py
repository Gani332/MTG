#!/usr/bin/env python3
"""Patch all_results.csv and summary.md after scripts/data/rescore_robot.py re-scored one robot in some recordings.

    python3 scripts/data/patch_reference_rescore.py RESULTS_ROOT ROBOT REC [REC ...]

RESULTS_ROOT is a results_final tree (a copy, never the frozen release) in which rescore_robot.py has rewritten
<method>/<ROBOT>/eval/result.json and the team_result.json of every team containing ROBOT. For each REC (path relative to
RESULTS_ROOT, e.g. S5/2026-12-10_8robots_run1) the matching all_results.csv rows (robot rows of ROBOT, team rows whose
unit contains ROBOT) get ate_m, coverage and RPE from those files; status and solver fields are kept (a change of a few
mm cannot cross the divergence threshold, which is the room diagonal). summary.md of each REC is rewritten from the
patched rows in merge_final.py's format. Writes patch_<ROBOT>.json (old -> new ATE per row) at RESULTS_ROOT.
"""
import csv
import json
import sys
from pathlib import Path


def fmt(v, p=3):
    if v in (None, ""):
        return "—"
    try:
        return f"{float(v):.{p}f}"
    except ValueError:
        return str(v)


def main():
    root, robot, recs = Path(sys.argv[1]), sys.argv[2], sys.argv[3:]
    with open(root / "all_results.csv") as fh:
        rows = list(csv.DictReader(fh)); fields = list(rows[0])
    log = []
    for rec in recs:
        for x in rows:
            if x["recording"] != rec:
                continue
            base = root / rec / ("per_robot" if not x["method"].startswith("fleet/") else "fleet")
            mdir = base / (x["method"].split("/", 1)[1] if x["method"].startswith("fleet/") else x["method"])
            if x["unit"] == robot:
                p = mdir / robot / "eval" / "result.json"
                if not p.is_file():
                    continue
                h = json.loads(p.read_text()).get("headline", {})
                new = {"ate_m": h.get("ate_rmse_m"), "coverage": h.get("coverage"), "rpe_1s_m": h.get("rpe_1s_m"),
                       "rpe_1s_deg": h.get("rpe_1s_deg")}
            elif x["unit"].startswith("team") and robot in x["unit"].split("_"):
                p = mdir / x["unit"] / "team_result.json"
                if not p.is_file():
                    continue
                ts = json.loads(p.read_text()).get("team_score", {})
                new = {"ate_m": ts.get("planar_ate_rmse_m"), "coverage": ts.get("sample_coverage")}
            else:
                continue
            old = x["ate_m"]
            for k, v in new.items():
                x[k] = "" if v is None else repr(float(v))
            log.append({"recording": rec, "method": x["method"], "unit": x["unit"], "ate_old": old, "ate_new": x["ate_m"]})
        mine = [x for x in rows if x["recording"] == rec]
        md = [f"# {rec} (final-v1; {robot} MoCap reference re-scored, see patch_{robot}.json)", "",
              "| method | robot / team | status | ATE (m) | coverage | RPE 1 s (m / °) | converged | outer rounds |",
              "|---|---|---|---|---|---|---|---|"]
        md += [f"| {x['method']} | {x['unit']} | {x['status']} | {fmt(x['ate_m'])} | {fmt(x['coverage'], 2)} | "
               f"{fmt(x['rpe_1s_m'])} / {fmt(x['rpe_1s_deg'], 2)} | {fmt(x['converged'])} | {fmt(x['iterations'])} |"
               for x in mine]
        (root / rec / "summary.md").write_text("\n".join(md) + "\n")
    with open(root / "all_results.csv", "w", newline="") as fh:
        w = csv.DictWriter(fh, fieldnames=fields); w.writeheader(); w.writerows(rows)
    (root / f"patch_{robot}.json").write_text(json.dumps(log, indent=1) + "\n")
    print(f"{len(log)} rows patched in {len(recs)} recordings")


if __name__ == "__main__":
    main()
