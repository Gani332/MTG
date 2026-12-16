#!/usr/bin/env python3
"""Sensitivity of a visual-inertial method to camera-IMU extrinsic errors.

For each robot, the method is run with its committed calibration unperturbed (repeats measure run-to-run spread) and
with ONE parameter perturbed at a time: translation along each IMU axis, rotation about each IMU axis, time offset.
Each run is a normal pipeline job of that method (it must accept adapter cfg "perturbation", see
pipeline.orbslam3_vi.perturb) and is scored by the pipeline's evaluation against MoCap (scoring only).

  python3 -m pipeline.experiments.extrinsic_sensitivity CONFIG.json
  python3 -m pipeline.experiments.extrinsic_sensitivity CONFIG.json --summarise    # rebuild tables only

Config (paths may be relative to the config file; see pipeline/configs/sensitivity.example.json):
  run_out        a pipeline output root that already holds inputs/<robot>/ and truth/ (from pipeline/run.py)
  package        the dataset package of that run (robot data directories)
  robots         ["agv111", ...]
  method         adapter name (default "orbslam3_vi")
  grid           {"axes": ["x","y","z"], "translation_mm": [...], "rotation_deg": [...], "time_ms": [...]}
  repeats        unperturbed runs per robot (default 5); case_repeats: runs per perturbed case (default 1)
  jobs           parallel runs (default 4)
  out            results directory (default <run_out>/sensitivity_<method>)
  registry       default pipeline/robots.json; adapter_cfg: passed to the method (calib_root, orb, sif, binds, ...)
Writes <out>/<robot>/<case>/ (one pipeline job each) and <out>/results.json + results.md, always rebuilt from the
per-case evaluations on disk, so partial or repeated invocations never lose results.
"""
import json
import math
import statistics as st
import sys
import traceback
from concurrent.futures import ThreadPoolExecutor
from pathlib import Path

PUB = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(PUB))
from pipeline import adapters, evaluate  # noqa: E402

DEFAULT_GRID = {"axes": ["x", "y", "z"], "translation_mm": [-20, -10, -5, 5, 10, 20],
                "rotation_deg": [-2, -1, -0.5, 0.5, 1, 2], "time_ms": [-10, -5, 5, 10]}
ROT_NAME = {"x": "roll", "y": "pitch", "z": "yaw"}


def cases(grid, repeats, case_repeats):
    """-> [(case_dir_name, group, step_label, perturbation)]"""
    g = {**DEFAULT_GRID, **(grid or {})}
    out = [(f"unperturbed_r{i + 1}", "unperturbed", "", {}) for i in range(repeats)]
    pert = []
    for ax in g["axes"]:
        pert += [(f"t{ax}{d:+g}mm", f"translation {ax}", f"{d:+g} mm", {"translation_m": [ax, d / 1000]})
                 for d in g["translation_mm"]]
    for ax in g["axes"]:
        pert += [(f"{ROT_NAME[ax]}{d:+g}deg", f"rotation {ROT_NAME[ax]}", f"{d:+g}°",
                  {"rotation_rad": [ax, math.radians(d)]}) for d in g["rotation_deg"]]
    pert += [(f"time{d:+g}ms", "time offset", f"{d:+g} ms", {"time_s": d / 1000}) for d in g["time_ms"]]
    for name, group, step, p in pert:
        out += [(f"{name}_r{i + 1}", group, step, p) for i in range(case_repeats)]
    return out


def resolve(cfg_path):
    cfg_path = Path(cfg_path).resolve()
    cfg = json.loads(cfg_path.read_text())
    rel = lambda v: v if Path(v).is_absolute() else str((cfg_path.parent / v).resolve())
    for k in ("run_out", "package", "out", "registry"):
        if cfg.get(k):
            cfg[k] = rel(cfg[k])
    cfg.setdefault("method", "orbslam3_vi")
    cfg.setdefault("out", str(Path(cfg["run_out"]) / f"sensitivity_{cfg['method']}"))
    cfg.setdefault("registry", str(PUB / "pipeline" / "robots.json"))
    return cfg


def robot_dir(package, robot):
    p = Path(package)
    return p / robot if (p / robot).is_dir() else p / "sensors" / robot


def run_one(cfg, robot, case, perturbation):
    job = Path(cfg["out"]) / robot / case
    if (job / "eval" / "result.json").is_file():
        return
    ad = adapters.load(cfg["method"])
    acfg = {**cfg.get("adapter_cfg", {}), "inputs_root": str(Path(cfg["run_out"]) / "inputs"),
            "registry": cfg["registry"], "perturbation": perturbation or None}
    try:
        ad.run(robot_dir(cfg["package"], robot), robot, job, acfg)
        evaluate.main([str(job), str(Path(cfg["run_out"]) / "truth"), cfg["registry"]])
        (job / "error.txt").unlink(missing_ok=True)
    except SystemExit as e:
        job.mkdir(parents=True, exist_ok=True); (job / "error.txt").write_text(f"BLOCKED: {e}\n")
    except Exception:
        job.mkdir(parents=True, exist_ok=True); (job / "error.txt").write_text(traceback.format_exc())


def summarise(cfg):
    out = Path(cfg["out"]); rows = []
    for robot in cfg["robots"]:
        for case, group, step, p in cases(cfg.get("grid"), cfg.get("repeats", 5), cfg.get("case_repeats", 1)):
            job = out / robot / case
            r = {"robot": robot, "case": case, "group": group, "step": step, "perturbation": p}
            res = job / "eval" / "result.json"
            if res.is_file():
                h = json.loads(res.read_text())["headline"]
                info = json.loads((job / f"{cfg['method']}.json").read_text()) if (job / f"{cfg['method']}.json").is_file() else {}
                r.update(status="ok", ate_mm=round(1000 * h["ate_rmse_m"], 2), coverage=round(h["coverage"], 3),
                         resets=info.get("resets"), imu_initialised=info.get("imu_initialised"))
            elif (job / "error.txt").is_file():
                r.update(status="FAILED", error=(job / "error.txt").read_text().strip().splitlines()[-1][:200])
            else:
                r.update(status="not run")
            rows.append(r)
    (out / "results.json").write_text(json.dumps(rows, indent=1) + "\n")
    md = [f"# Extrinsic sensitivity: {cfg['method']}", ""]
    for robot in cfg["robots"]:
        R = [r for r in rows if r["robot"] == robot]
        base = [r["ate_mm"] for r in R if r["group"] == "unperturbed" and r["status"] == "ok"]
        md += [f"## {robot}", "",
               f"Unperturbed: {', '.join(f'{v:.1f}' for v in base) or '—'} mm"
               + (f" (mean {st.mean(base):.1f}, sd {st.stdev(base):.1f})" if len(base) > 1 else ""), ""]
        groups = []
        for r in R:
            if r["group"] != "unperturbed" and r["group"] not in groups:
                groups.append(r["group"])
        for gname in groups:
            G = [r for r in R if r["group"] == gname]
            steps = list(dict.fromkeys(r["step"] for r in G))
            cell = lambda s: " / ".join(f"{r['ate_mm']:.1f}" if r["status"] == "ok" else r["status"]
                                        for r in G if r["step"] == s)
            md += [f"| {gname} | " + " | ".join(steps) + " |", "|---" * (len(steps) + 1) + "|",
                   "| ATE (mm) | " + " | ".join(cell(s) for s in steps) + " |", ""]
        cov = [r["coverage"] for r in R if r["status"] == "ok"]
        if cov:
            md += [f"Coverage across runs: {min(cov):.0%}–{max(cov):.0%}. "
                   f"Runs: {sum(r['status'] == 'ok' for r in R)} ok, {sum(r['status'] == 'FAILED' for r in R)} failed, "
                   f"{sum(r['status'] == 'not run' for r in R)} not run.", ""]
    (out / "results.md").write_text("\n".join(md) + "\n")
    return rows


def main(argv=None):
    argv = sys.argv[1:] if argv is None else argv
    cfg = resolve(argv[0])
    Path(cfg["out"]).mkdir(parents=True, exist_ok=True)
    (Path(cfg["out"]) / "config.resolved.json").write_text(json.dumps(cfg, indent=1) + "\n")
    if "--summarise" not in argv:
        todo = [(robot, c, p) for robot in cfg["robots"]
                for c, _, _, p in cases(cfg.get("grid"), cfg.get("repeats", 5), cfg.get("case_repeats", 1))]
        with ThreadPoolExecutor(cfg.get("jobs", 4)) as ex:
            list(ex.map(lambda t: run_one(cfg, *t), todo))
    rows = summarise(cfg)
    print((Path(cfg["out"]) / "results.md").read_text())
    return rows


if __name__ == "__main__":
    main()
