#!/usr/bin/env python3
"""13 Dec: S6 results table from the jobs copied into results_final/S6 (pull_s6.sh).

Writes results_final/S6/s6_results.csv (one row per run x mode x method x profile, all 75 planned jobs, so missing
ones show as pending) and S6/README.md (team-ATE tables + layout + status). Nothing is re-scored: batch numbers come
from each job's summary.json/summary.md (frozen pipeline.evaluate), online ones from score.log (pipeline.online_score).

Status rules:
  ok        scored, finite team ATE <= room diagonal
  diverged  (14 Dec: the main merge's rule) ATE above the diagonal of the run's MoCap truth extent, or
            non-finite. Batch: the team row or any robot row (one diverged robot invalidates the team estimate).
            Online: team ATE only (per-robot online ATE is not scored), or the scorer could not run because the final
            estimate is non-finite (checked on the trajectories)
  pending   job not finished (not copied yet)
"""
import csv, json, math, re
from pathlib import Path

S6 = Path("/Volumes/LaCie/ORKAR-Data/results_final/S6")
RUNS = ["2026-12-08_10robots_run1", "2026-12-08_10robots_run2", "2026-12-08_10robots_run3"]
PROFILES = ["C0", "C1", "C2", "C3", "C4"]
PLAN = [("batch", m) for m in ("gbp", "admm", "mesa")] + [("online", m) for m in ("gbp", "mesa")]
PROF_TXT = {"C0": "nominal link", "C1": "cap (50% of C0 median payload)", "C2": "cap + 100 ms delay + 5% loss",
            "C3": "cap + 100 ms delay", "C4": "cap + 5% loss"}
TRUTH = Path("/Volumes/LaCie/ORKAR-Data/_staging_final/truth")
REC = {"2026-12-08_10robots_run1": "s4d8r1", "2026-12-08_10robots_run2": "s4d8r2", "2026-12-08_10robots_run3": "s4d8r3"}


def room_diagonal_m(run):
    xs, ys = [], []
    with open(TRUTH / REC[run] / "truth_floor.csv") as fh:
        for r in csv.DictReader(fh):
            xs.append(float(r["x_m"])); ys.append(float(r["y_m"]))
    return math.hypot(max(xs) - min(xs), max(ys) - min(ys))


DIAG = {r: room_diagonal_m(r) for r in RUNS}


def nonfinite_traj(d: Path) -> bool:
    for t in d.rglob("trajectory.tum"):
        for line in t.open():
            p = line.split()
            if len(p) >= 4 and not line.startswith("#"):
                return not all(math.isfinite(float(x)) for x in p[1:4])
    return False


def batch_row(j: Path, diag: float):
    s = json.loads((j / "summary.json").read_text())
    f = next(x for x in s if x["robot"] == "fleet")
    sv = f.get("adapter", {}).get("solver", {}); cm = sv.get("comm", {}) or {}
    md = (j / "summary.md").read_text()
    m = re.search(r"\| team:[^|]*\| ok \| ([^ |]+) \| ([0-9.]+%)", md)
    ate = float(m.group(1)) if m else float("nan")
    robots = [float(x) for x in re.findall(r"\| [a-z_]+_lidar_lidarloops \| agv\d+ \| ok \| ([^ |]+) \|", md)]
    st = "ok" if math.isfinite(ate) and ate <= diag and all(math.isfinite(x) and x <= diag for x in robots) else "diverged"
    return dict(status=st, team_ate_m=ate, team_coverage=m.group(2) if m else "",
                converged=sv.get("converged"), iterations=sv.get("iterations"),
                bytes_total_mb=round(cm.get("bytes_total", 0) / 1e6, 2), messages_lost=sum((cm.get("messages_lost") or {}).values()),
                solve_wall_s=sv.get("solve_wall_s"))


def online_row(j: Path, diag: float):
    t = (j / "score.log").read_text(); i = t.rfind("\n{\n")
    try:
        s = json.loads(t[i + 1:]) if i >= 0 else None
    except json.JSONDecodeError:
        s = None
    if s is None:
        st = "diverged" if nonfinite_traj(j) else "score_failed"
        return dict(status=st, team_ate_m=float("nan"), note="non-finite final estimate; scorer not run" if st == "diverged" else "see score.log")
    ate = next(iter(s["final_team_ate_m"].values()))
    ce = s.get("coverage_end", {}); cl = s.get("closures", {})
    return dict(status="ok" if math.isfinite(ate) and ate <= diag else "diverged", team_ate_m=ate, merges=s.get("merges"),
                correct_pair_frac_end=ce.get("correct_pair_frac"), largest_correct_set_end=ce.get("largest_correct_set"),
                lidar_closures_activated=f'{cl.get("lidar", {}).get("activated")}/{cl.get("lidar", {}).get("n")}',
                sight_delay_remote_s_median=cl.get("sight", {}).get("delay_remote_s_median"), wall_s=s.get("wall_s"))


rows = []
for run in RUNS:
    for mode, meth in PLAN:
        for p in PROFILES:
            j = S6 / run / mode / f"{meth}_{p}"
            r = dict(run=run, mode=mode, method=meth, profile=p, profile_desc=PROF_TXT[p])
            r.update({"status": "pending"} if not (j / ".pulled").exists() else
                     (batch_row(j, DIAG[run]) if mode == "batch" else online_row(j, DIAG[run])))
            rows.append(r)

cols = ["run", "mode", "method", "profile", "profile_desc", "status", "team_ate_m", "team_coverage", "converged", "iterations",
        "bytes_total_mb", "messages_lost", "solve_wall_s", "merges", "correct_pair_frac_end", "largest_correct_set_end",
        "lidar_closures_activated", "sight_delay_remote_s_median", "wall_s", "note"]
with (S6 / "s6_results.csv").open("w", newline="") as fh:
    w = csv.DictWriter(fh, cols); w.writeheader()
    for r in rows:
        w.writerow({k: r.get(k, "") for k in cols})


def cell(r):
    if r["status"] == "ok":
        return f'{r["team_ate_m"]:.3f}'
    if r["status"] == "diverged":
        a = r["team_ate_m"]
        return f"diverged ({a:.3g} m)" if math.isfinite(a) else "diverged"
    return r["status"]


L = ["# S6 communication-robustness replay: results (14 Dec 2026)", "",
     "Replay of the three 8 Dec S4 10-robot recordings under five simulated link profiles (no new robot runs).",
     "Frozen pipeline `final-v1` (3c2a55f) plus the online-MESA exchange fix 96b97ff.",
     "Batch GBP C1-C4 use the vectorised GBP engine (`gbp_fast`, same algorithm and channel; checked identical to "
     "`gbp_core`). C0 and every other method use the frozen engine.", "",
     "| Profile | Link |", "|---|---|"] + [f"| {p} | {PROF_TXT[p]} |" for p in PROFILES] + [""]
L += ["## Team ATE (m), runs 1 / 2 / 3", "", "| Mode | Method | " + " | ".join(PROFILES) + " |", "|---|---|" + "---|" * 5]
for mode, meth in PLAN:
    cells = []
    for p in PROFILES:
        rr = [next(r for r in rows if r["run"] == run and r["mode"] == mode and r["method"] == meth and r["profile"] == p) for run in RUNS]
        cells.append(" / ".join(cell(r) for r in rr))
    L.append(f"| {mode} | {meth.upper()} | " + " | ".join(cells) + " |")
n = {s: sum(r["status"] == s for r in rows) for s in ("ok", "diverged", "pending", "score_failed")}
L += ["", f"Jobs: {n['ok']} ok, {n['diverged']} diverged, {n['pending']} pending, {n['score_failed']} score failed (of {len(rows)}).", "",
      "## Notes", "",
      "- **Batch** = the whole recorded graph solved once with one partition per robot and the simulated link "
      "(`pipeline/comm.py`). ADMM's 500-iteration cap applies; `converged` and `iterations` are in the CSV.",
      "- **Online** = causal incremental replay at 100 ms ticks (Riyaadh's 9 Dec protocol). `merges`, "
      "`correct_pair_frac_end` and closure delays are in the CSV; full detail in each job's `score.log`.",
      "- **Diverged** = ATE above the diagonal of the run's MoCap truth extent (the room), for the team or any robot "
      f"(batch); the same rule as the main results. Diagonals: {', '.join(f'{DIAG[r]:.2f} m' for r in RUNS)}.",
      "- Diverged results are reported, not hidden: batch MESA under delay (C2, C3) and online MESA under every "
      "constrained profile end with non-finite or km-scale estimates (overflow -> singular local systems in `run.log`). "
      "GTSAM/GBP converge on the same graphs, so this is MESA's consensus dynamics, not the data.",
      "- `solve_wall_s` of batch GBP C1-C4 is from the vectorised engine and is not comparable with C0 or the other "
      "methods (frozen per-factor engine; about 6x slower on C0 for the same result). Batch GBP uses all 400 loading "
      "rounds in every profile (`converged` False), as in the main results.",
      "- Swarm-SLAM S6 is on hold (needs the RGB-D bags staged).",
      "", "## Layout", "",
      "`<run>/batch/<method>_<profile>/`: `summary.md|json` (per-robot + team table, solver and link statistics), "
      "`<method>_lidar_lidarloops/<robot>/trajectory.tum` + `eval/`, `team_*/`, `fleet.json`, `graph.json`, `maps/`, "
      "`config.json`, `run.log`.", "",
      "`<run>/online/<method>_<profile>/`: `<method>_online/<robot>/trajectory.tum` + `eval/`, `score.log`, "
      "`online_cfg.json`, `run.log`.", "",
      "Truth for scoring: `results_final/S4/N10/<run>/truth/`. Per-job `inputs/`, `truth/` and `rtabmap_vo/` copies "
      "are left out (identical to the S4 N10 inputs).", ""]
(S6 / "README.md").write_text("\n".join(L))
print("\n".join(L[:30]))
