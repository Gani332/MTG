#!/usr/bin/env python3
"""Build ORKAR-Data/results_final/ from the final-run staging area (pull_final.sh). Copies only; staging, the hosts
and results_20261212 are never modified.

    python3 merge_final.py [--recs s4n2d11 ...]

Per recording <Scenario>/[N<k>/]<date>_<N>robots[_runK]/:
  per_robot/<method>/<robot>/   ORB-SLAM3 (both), OpenVINS, RTAB-Map VO, wheel, wheel+gyro: trajectory + logs, and
                                eval/ = the final-v1 re-score (eval_final/ on the hosts; identical to the earlier score
                                within 1 mm)
  per_robot/slam_toolbox/       final-v1 SLAM Toolbox (adapter node spacing 0.2 m / 0.15 rad / 0.2 s)
  per_robot/slam_toolbox_def/   ablation: package-default node spacing 0.5 / 0.5 / 0.5
  fleet/gbp, admm, mesa, mesa_gn  final-v1 fleet back ends (the solver output folder + config, log, job, summary)
  fleet/swarm_slam_off, _on     Swarm-SLAM (unchanged code since its run; trajectories re-scored where on a host)
  fleet/gtsam                   GTSAM centralised reference (same graph as the fleet back ends)
  truth/                        MoCap truth used for every score
RTAB-Map VO and ORB-SLAM3 RGB-D of the robots whose registry camera time shift was not yet applied when they ran
(12 Dec fix) are taken from _staging_final/per_robot_tsfix/ (corrected trajectory + its score, tsfix.json).
Writes results_final/all_results.csv (one row per method x robot, and per team for the fleet back ends) and a
per-recording summary.md.
"""
import argparse
import csv
import json
import math
import os
import shutil
from pathlib import Path

L = Path("/Volumes/LaCie/ORKAR-Data")
ST = L / "_staging_final"
OUT = Path(os.environ.get("OUT") or L / "results_final")   # OUT=<dir> for a test build
OLD = L / "results_20261212"
RESC = Path("/private/tmp/claude-501/-Users-omarahmed-Desktop-UCL-Year-3-Group-Project---Distributed-SLAM/"
            "8ef89ba6-f9a0-49ba-9c38-f850a6db5593/scratchpad/rescore_lacie")
PATHS = {
    "s1r1": "S1/2026-12-07_8robots_run1", "s1d11r2": "S1/2026-12-11_8robots_run2", "s1d11r3": "S1/2026-12-11_8robots_run3",
    "s2r1": "S2/2026-12-07_8robots", "s2r2f": "S2/2026-12-07_8robots_run2", "s2r3f": "S2/2026-12-07_8robots_run3",
    "s3ad10r1": "S3/S3A/2026-12-10_8robots_run1", "s3ad10r2": "S3/S3A/2026-12-10_8robots_run2",
    "s3ad10r3": "S3/S3A/2026-12-10_8robots_run3", "s3bd10r1": "S3/S3B/2026-12-10_8robots_run1",
    "s3bd10r2": "S3/S3B/2026-12-10_8robots_run2", "s3bd10r3": "S3/S3B/2026-12-10_8robots_run3",
    "s4n2d2": "S4/N2/2026-12-02_2robots", "s4n2d11": "S4/N2/2026-12-11_2robots_run2",
    "s4n4d1": "S4/N4/2026-12-01_4robots", "s4n4d11": "S4/N4/2026-12-11_4robots_run2",
    "s4n6d1": "S4/N6/2026-12-01_6robots", "s4n6d11": "S4/N6/2026-12-11_6robots_run2",
    "s4n8": "S4/N8/2026-12-07_8robots",
    "s4d8r1": "S4/N10/2026-12-08_10robots_run1", "s4d8r2": "S4/N10/2026-12-08_10robots_run2",
    "s4d8r3": "S4/N10/2026-12-08_10robots_run3",
    "s5h1": "S5/2026-12-10_8robots_run1", "s5h2": "S5/2026-12-10_8robots_run2", "s5h3": "S5/2026-12-10_8robots_run3",
    "s7d8r1": "S7/2026-12-08_8robots_run1", "s7d8r2": "S7/2026-12-08_8robots_run2", "s7d8r3": "S7/2026-12-08_8robots_run3",
    # S4 N10 cut to 360 s (fleet back ends only; the per-robot methods are scored on the full runs above)
    "s4d8r1_360": "S4/N10_360s/2026-12-08_10robots_run1", "s4d8r2_360": "S4/N10_360s/2026-12-08_10robots_run2",
    "s4d8r3_360": "S4/N10_360s/2026-12-08_10robots_run3",
}
LACIE_ONLY = {"s1r1", "s2r1", "s4n4d1", "s4n6d1", "s4n8"}   # per_robot from results_20261212 + Mac re-score
PER_ROBOT = ["orbslam3", "orbslam3_vi", "openvins", "rtabmap_vo", "wheel_odom_reint", "wheel_gyro"]
FLEET = {"gbp": "out_gbp", "admm": "out_admm", "mesa": "out_mesa", "mesa_gn": "out_mesa_gn", "gtsam": "out_gtsam"}
TSFIX = ST / "per_robot_tsfix"   # time-shift-corrected camera trajectories + their score (tsfix_lacie.py, 13 Dec)
SKIP = shutil.ignore_patterns("._*", "eval_final", "orb_input", "ros_input", "ros_logs", "bag", "rgbd", "cslam_logs")


LABELS_ONLY = False   # --labels-only: re-derive status/CSV/summaries from what is already in OUT, copy nothing


def copytree(src, dst, ignore=SKIP):
    if src.is_dir() and not LABELS_ONLY:
        shutil.copytree(src, dst, ignore=ignore, dirs_exist_ok=True)


def head(p):
    try:
        return json.loads(Path(p).read_text()).get("headline", {})
    except (OSError, ValueError):
        return {}


def robot_rows(rec, method, mdir, rows):
    for r in sorted(d for d in mdir.iterdir() if d.is_dir() and d.name.startswith("agv") and d.name[3:].isdigit()):
        h = head(r / "eval" / "result.json")
        err = (r / "error.txt").is_file() or (r / "blocked.txt").is_file()
        rows.append({"recording": PATHS[rec], "method": method, "unit": r.name,
                     "status": "ok" if h.get("ate_rmse_m") is not None else ("failed" if err else "no score"),
                     "ate_m": h.get("ate_rmse_m"), "coverage": h.get("coverage"), "rpe_1s_m": h.get("rpe_1s_m"),
                     "rpe_1s_deg": h.get("rpe_1s_deg"), "converged": "", "iterations": ""})


def per_robot(rec, dst, rows):
    src = (OLD / PATHS[rec] / "per_robot") if rec in LACIE_ONLY else (ST / "per_robot" / rec)
    for m in PER_ROBOT:
        if not (src / m).is_dir():
            continue
        copytree(src / m, dst / m)
        if LABELS_ONLY:
            robot_rows(rec, m, dst / m, rows)
            continue
        resc = (RESC / rec / "per_robot" / m) if rec in LACIE_ONLY else (src / m)
        for r in (dst / m).iterdir():
            ef = resc / r.name / "eval_final"
            fx = TSFIX / rec / m / r.name
            if r.is_dir() and fx.is_dir():          # corrected trajectory replaces the copied one; its score is eval/
                for f in ("trajectory.tum", "trajectory.json", "tsfix.json"):
                    shutil.copy2(fx / f, r / f)
                ef = fx / "eval_final"
            if r.is_dir() and ef.is_dir():          # eval/ = the final-v1 score
                shutil.rmtree(r / "eval", ignore_errors=True)
                shutil.copytree(ef, r / "eval", ignore=shutil.ignore_patterns("._*"))
        robot_rows(rec, m, dst / m, rows)
    for tag, name in (("", "slam_toolbox"), ("_def", "slam_toolbox_def")):
        s = ST / "fleet" / rec / f"out_slam_toolbox{tag}"
        if (ST / "fleet" / rec / f".done_st{tag}").exists() and s.is_dir():
            copytree(s, dst / name)
            robot_rows(rec, name, dst / name, rows)


def fleet(rec, dst, rows):
    for name, o in FLEET.items():
        s = ST / "fleet" / rec / o
        failed = (ST / "fleet" / rec / f".failed_{o[4:]}").exists()   # finished but diverged: reported, not dropped
        if not ((ST / "fleet" / rec / f".done_{o[4:]}").exists() or failed) or not s.is_dir():
            continue
        alg = [d for d in s.iterdir() if d.is_dir() and d.name.split("_")[0] in ("gbp", "admm", "mesa", "gtsam")]
        if len(alg) != 1:
            continue
        copytree(alg[0], dst / name)
        for f in ([] if LABELS_ONLY else s.iterdir()):
            if f.is_file() and not f.name.startswith("._"):
                shutil.copy2(f, dst / name / f.name)
        fj = {}
        try:
            fj = json.loads((alg[0] / "fleet.json").read_text())
        except (OSError, ValueError):
            pass
        sol = fj.get("solver", {})
        n0 = len(rows)
        robot_rows(rec, f"fleet/{name}", dst / name, rows)
        if failed:
            for x in rows[n0:]:
                x["status"] = "diverged"
        for t in sorted(d for d in (dst / name).iterdir() if d.is_dir() and d.name.startswith("team")):
            try:
                ts = json.loads((t / "team_result.json").read_text()).get("team_score", {})
            except (OSError, ValueError):
                ts = {}
            rows.append({"recording": PATHS[rec], "method": f"fleet/{name}", "unit": t.name,
                         "status": "diverged" if failed else ("ok" if ts.get("planar_ate_rmse_m") is not None else "no score"),
                         "ate_m": ts.get("planar_ate_rmse_m"), "coverage": ts.get("sample_coverage"), "rpe_1s_m": None,
                         "rpe_1s_deg": None,
                         "converged": sol.get("converged", ""),
                         "iterations": sol.get("outer_iterations", sol.get("iterations", ""))})
    sw = (OLD / PATHS[rec] / "fleet") if rec in LACIE_ONLY else (ST / "per_robot" / rec)
    for a, b in (("swarmslam_off", "swarm_slam_off"), ("swarmslam_on", "swarm_slam_on")):
        s = sw / (b if rec in LACIE_ONLY else a)
        if s.is_dir():
            copytree(s, dst / b)
            robot_rows(rec, f"fleet/{b}", dst / b, rows)


def truth_diagonal_m(truth_dir):
    """Diagonal of the MoCap truth's x/y extent for this recording (the room the robots drove in)."""
    xs, ys = [], []
    try:
        with open(truth_dir / "truth_floor.csv") as fh:
            for r in csv.DictReader(fh):
                xs.append(float(r["x_m"])); ys.append(float(r["y_m"]))
    except (OSError, ValueError, KeyError):
        return None
    return math.hypot(max(xs) - min(xs), max(ys) - min(ys)) if xs else None


def mark_diverged(rows, diag):
    """An estimate whose ATE exceeds the diagonal of the area the robots actually drove in has left the room: label it
    diverged, whatever its method reported (rule adopted 13 Dec). A fleet team row inherits divergence from any of
    its robots (one diverged robot means the merged map is not valid)."""
    if diag:
        for x in rows:
            if x["status"] == "ok" and x["ate_m"] is not None and (not math.isfinite(x["ate_m"]) or x["ate_m"] > diag):
                x["status"] = "diverged"
    bad = {x["method"] for x in rows if x["method"].startswith("fleet/") and not x["unit"].startswith("team")
           and x["status"] == "diverged"}
    for x in rows:
        if x["unit"].startswith("team") and x["method"] in bad and x["status"] == "ok":
            x["status"] = "diverged"


def fmt(v, p=3):
    return "—" if v in (None, "") else (f"{v:.{p}f}" if isinstance(v, float) else str(v))


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--recs", nargs="*", default=list(PATHS))
    ap.add_argument("--labels-only", action="store_true")
    a = ap.parse_args()
    global LABELS_ONLY
    LABELS_ONLY = a.labels_only
    allrows = []
    for rec in a.recs:
        d = OUT / PATHS[rec]
        rows = []
        per_robot(rec, d / "per_robot", rows)
        fleet(rec, d / "fleet", rows)
        copytree(ST / "truth" / rec, d / "truth")
        mark_diverged(rows, truth_diagonal_m(d / "truth"))
        md = [f"# {PATHS[rec]} (final-v1)", "", "| method | robot / team | status | ATE (m) | coverage | RPE 1 s (m / °) | converged | outer rounds |",
              "|---|---|---|---|---|---|---|---|"]
        md += [f"| {x['method']} | {x['unit']} | {x['status']} | {fmt(x['ate_m'])} | {fmt(x['coverage'], 2)} | "
               f"{fmt(x['rpe_1s_m'])} / {fmt(x['rpe_1s_deg'], 2)} | {fmt(x['converged'])} | {fmt(x['iterations'])} |" for x in rows]
        (d / "summary.md").write_text("\n".join(md) + "\n")
        allrows += rows
        print(f"{rec}: {len(rows)} rows -> {d}", flush=True)
    with open(OUT / "all_results.csv", "w", newline="") as fh:
        w = csv.DictWriter(fh, fieldnames=list(allrows[0])) if allrows else None
        if w:
            w.writeheader(); w.writerows(allrows)


if __name__ == "__main__":
    main()
