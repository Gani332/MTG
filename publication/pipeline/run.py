#!/usr/bin/env python3
"""run.py <config.json>: robots x algorithms -> trajectories -> automatic evaluation against reference -> summary.

Config:
  {"package": "/path/to/run",             dataset bundle root; may be omitted with "only_runtime": "local"
                                            when out already holds the cached inputs (needs "robots", "truth")
   "out": "/path/to/results",               results root (never inside the package)
   "algorithms": ["wheel_odom_reint", ...], per-robot adapter module names (pipeline/adapters)
   "fleet_algorithms": ["swarmslam"],       optional collaborative adapters (pipeline/fleet): all robots at once,
                                            after the per-robot adapters they REQUIRE; scored per robot and per
                                            shared-map team (one alignment)
   "truth": "/path/to/canonical/truth",     optional normalized reference directory
   "robots": ["agv101", ...],               optional; default: roster from the package manifest
   "registry": "pipeline/robots.json",      optional
   "preprocessing": {"apriltag": {"enabled": false}}, optional shared-input processing settings
   "maps": true, "maps_jobs": 4,            default: after all jobs, 2D occupancy + 3D voxel maps (pipeline.maps) of
                                            every method this run produced, into out/maps/<method>/{2d,3d}
   "only_runtime": "local"}                 optional: skip per-robot and fleet adapters with another RUNTIME
                                            (reported, not dropped). GBP is "local": run the container methods
                                            with "container" on a Singularity host, pull the results
                                            (runtime/pull_for_local.sh), then run GBP locally with "local"
                                            ("vanilla" is accepted as an older name for "container")

Canonical truth contains truth_floor.csv and either floor_plane.json or evaluation_window.json. Dataset-specific
MCAP preparation belongs in a data-source adapter; the runner and estimator adapters consume the same canonical
truth/trajectory contracts regardless of scenario. Existing S4 bundles remain supported automatically.

Layout written: out/truth/ (when truth is built), out/<algorithm>/<robot>/{trajectory.*, eval/}, out/summary.json,
out/summary.md. Each job is independent: failures and blocked jobs are recorded and the exit code is non-zero if
any job failed or was blocked.
"""
import json
import subprocess
import sys
import time
import traceback
from pathlib import Path

PUB = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(PUB))
from pipeline import adapters, evaluate, fleet  # noqa: E402

SC = PUB / "physical_profile" / "slam_comparison"


def package_robots(package):
    """Read an ordered roster from supported run manifests without requiring a scenario name."""
    for path in (package / "manifest" / "run.json", package / "manifest.json"):
        if not path.is_file():
            continue
        manifest = json.loads(path.read_text())
        routes = manifest.get("routes")
        if isinstance(routes, dict) and routes:
            return sorted(routes)
        robots = manifest.get("robots")
        if isinstance(robots, dict) and robots:
            return list(robots)
        if isinstance(robots, list) and robots:
            names = [item["name"] if isinstance(item, dict) else item for item in robots]
            if all(isinstance(name, str) and name for name in names):
                return names
    raise ValueError(
        f"no robot roster found in {package / 'manifest/run.json'} or {package / 'manifest.json'}; "
        "supply robots explicitly in the run config"
    )


def canonical_truth(path):
    """Validate the scenario-neutral truth directory consumed by the evaluator."""
    path = Path(path).resolve()
    required = path / "truth_floor.csv"
    if not required.is_file():
        raise FileNotFoundError(f"canonical truth is missing {required}")
    if not ((path / "floor_plane.json").is_file() or (path / "evaluation_window.json").is_file()
            or (path / "s4_timing_recheck.json").is_file()):
        raise FileNotFoundError(
            f"canonical truth in {path} needs floor_plane.json or evaluation_window.json"
        )
    return path


def build_truth(package, out, supplied=None):
    if supplied is not None:
        return canonical_truth(supplied)
    bundled = package / "truth"
    if (bundled / "truth_floor.csv").is_file():
        return canonical_truth(bundled)

    manifest_path = package / "manifest.json"
    if not (package / "source.mcap").is_file() or not manifest_path.is_file():
        raise FileNotFoundError(
            "no canonical truth found; provide config.truth or prepare dataset truth through a source adapter"
        )
    manifest = json.loads(manifest_path.read_text())
    if not all(key in manifest for key in ("routes", "offset_deg", "record_release_epoch", "scored_seconds")):
        raise ValueError(
            "package has no canonical truth and its manifest is not a supported legacy S4 truth source; "
            "provide config.truth"
        )
    truth = out / "truth"
    if (truth / "truth_floor.csv").exists() and (truth / "s4_timing_recheck.json").exists():
        return truth
    ext = out / "truth_extract"
    subprocess.run([sys.executable, str(SC / "extract_s4_truth.py"), str(package), str(ext)], check=True)
    subprocess.run([sys.executable, str(SC / "make_real_truth.py"), str(ext), str(truth)], check=True)
    (truth / "s4_timing_recheck.json").write_text((ext / "s4_timing_recheck.json").read_text())
    (truth / "extract_s4.json").write_text((ext / "extract_s4.json").read_text())
    return truth


def main(cfg_path):
    cfg_path = Path(cfg_path).resolve()
    cfg = json.loads(cfg_path.read_text())
    if cfg.get("only_runtime") == "vanilla":   # older name for the container runtime
        cfg["only_runtime"] = "container"
    resolve = lambda value: (cfg_path.parent / value).resolve() if not Path(value).is_absolute() else Path(value)
    out = resolve(cfg["out"])
    if cfg.get("package"):
        package = resolve(cfg["package"])
        if package in out.parents or out == package:
            raise SystemExit("out must not be inside the package")
    elif cfg.get("only_runtime") == "local" and cfg.get("robots") and cfg.get("truth"):
        package = None   # second step on another machine: every input comes from out (runtime/pull_for_local.sh)
    else:
        raise SystemExit('config needs "package" (it may be omitted only with "only_runtime": "local", '
                         '"robots" and "truth")')
    out.mkdir(parents=True, exist_ok=True)
    registry = resolve(cfg["registry"]) if cfg.get("registry") else PUB / "pipeline" / "robots.json"
    robots = cfg.get("robots") or package_robots(package)
    from pipeline import inputs as _inputs
    _inputs.check_calibration(out / "inputs", None, registry)   # refuse stale calibration before anything runs
    truth = build_truth(package, out, resolve(cfg["truth"]) if cfg.get("truth") else None)
    rows, failed, blocked = [], 0, 0
    for name in cfg["algorithms"]:
        ad = adapters.load(name)
        for r in robots:
            job = out / name / r
            rec = {"algorithm": name, "robot": r, "runtime": ad.RUNTIME}
            if cfg.get("only_runtime") and ad.RUNTIME != cfg["only_runtime"]:
                rec["status"] = f"skipped (runtime {ad.RUNTIME})"; rows.append(rec); continue
            t0 = time.time()
            try:
                if package is None:
                    raise FileNotFoundError(f"no package configured; {name} needs the robot data")
                robot_dir = package / r
                if not robot_dir.is_dir() and (package / "sensors" / r).is_dir():
                    robot_dir = package / "sensors" / r
                if not robot_dir.is_dir():
                    raise FileNotFoundError(f"no data directory for robot {r} in {package}")
                adapter_cfg = dict(cfg.get("adapter_cfg", {}).get(name, {}))
                if "preprocessing" in cfg:
                    adapter_cfg["preprocessing"] = cfg["preprocessing"]
                rec["adapter"] = ad.run(robot_dir, r, job, adapter_cfg)
                res = evaluate.main([str(job), str(truth), str(registry)])
                rec.update(status="ok", headline=res["headline"], seconds=round(time.time() - t0, 1),
                           path_ratio=res["alignment"].get("path_length_m", {}).get("ratio"),
                           yaw_ratio=res["alignment"].get("total_yaw_deg", {}).get("ratio"))
            except SystemExit as e:  # a deliberate refusal (e.g. no committed calibration): blocked, not a crash
                blocked += 1
                rec.update(status="BLOCKED", error=str(e))
                job.mkdir(parents=True, exist_ok=True)
                (job / "blocked.txt").write_text(str(e) + "\n")
            except Exception as e:  # recorded, never silently dropped
                failed += 1
                rec.update(status="FAILED", error=f"{type(e).__name__}: {e}")
                (job).mkdir(parents=True, exist_ok=True)
                (job / "error.txt").write_text(traceback.format_exc())
            rows.append(rec)
    for name in cfg.get("fleet_algorithms", []):
        rec = {"algorithm": name, "robot": "fleet", "runtime": None}
        try:
            fa = fleet.load(name)
            rec["runtime"] = fa.RUNTIME
            if cfg.get("only_runtime") and fa.RUNTIME != cfg["only_runtime"]:
                rec["status"] = f"skipped (runtime {fa.RUNTIME})"; rows.append(rec); continue
            missing = [d for d in fa.REQUIRES if d not in cfg["algorithms"]]
            if missing:
                raise SystemExit(f"{name} needs per-robot adapters {missing} in 'algorithms'")
            fcfg = dict(cfg.get("adapter_cfg", {}).get(name, {}))
            t0 = time.time()
            rec.update(adapter=fa.run(package, robots, out, fcfg), status="ok", seconds=round(time.time() - t0, 1))
        except SystemExit as e:
            blocked += 1; rec.update(status="BLOCKED", error=str(e)); rows.append(rec); continue
        except Exception as e:
            failed += 1; rec.update(status="FAILED", error=f"{type(e).__name__}: {e}")
            (out / name).mkdir(parents=True, exist_ok=True)
            (out / name / "error.txt").write_text(traceback.format_exc()); rows.append(rec); continue
        rows.append(rec)
        for cdir in [out / name] + sorted(out.glob(f"{name}_*")):
            if not (cdir / "fleet.json").is_file():
                continue
            fl = json.loads((cdir / "fleet.json").read_text())
            for r in robots:
                job = cdir / r
                rr = {"algorithm": cdir.name, "robot": r, "runtime": fa.RUNTIME}
                if not (job / "trajectory.tum").is_file():
                    rr["status"] = "MISSING (not in final graph)"; rows.append(rr); continue
                try:
                    res = evaluate.main([str(job), str(truth), str(registry)])
                    rr.update(status="ok", headline=res["headline"],
                              path_ratio=res["alignment"].get("path_length_m", {}).get("ratio"),
                              yaw_ratio=res["alignment"].get("total_yaw_deg", {}).get("ratio"))
                except Exception as e:
                    failed += 1; rr.update(status="FAILED", error=f"{type(e).__name__}: {e}")
                rows.append(rr)
            for group in fl.get("shared_frame_groups", []):
                tr = {"algorithm": cdir.name, "robot": "team:" + "+".join(group), "runtime": fa.RUNTIME}
                try:
                    res = evaluate.team([cdir / g for g in group], truth, registry, cdir / ("team_" + "_".join(group)))
                    ts = res["team_score"]
                    tr.update(status="ok", headline={"ate_rmse_m": ts.get("planar_ate_rmse_m"),
                                                     "coverage": ts.get("sample_coverage")},
                              team=res["per_robot"])
                except Exception as e:
                    failed += 1; tr.update(status="FAILED", error=f"{type(e).__name__}: {e}")
                rows.append(tr)
            rows.append({"algorithm": cdir.name, "robot": "loops", "status":
                         f"inter-robot loop closures accepted {fl['inter_robot_loops']['accepted']} / "
                         f"{fl['inter_robot_loops']['messages']}; shared map groups {fl['shared_frame_groups'] or 'none'}"})
    if cfg.get("maps", True):   # standard 2D occupancy + 3D voxel maps for the methods this run produced (pipeline.maps)
        from pipeline import maps as MAPS
        ran = list(cfg["algorithms"])
        for name in cfg.get("fleet_algorithms", []):
            ran += [d.name for d in [out / name] + sorted(out.glob(f"{name}_*")) if d.is_dir()]
        ran = [m for m in dict.fromkeys(ran) if (out / m).is_dir() and MAPS.method_robots(out / m)]
        if ran:
            try:
                for mr in MAPS.build(out, truth=truth, registry=registry, methods=ran, jobs=cfg.get("maps_jobs", 4)):
                    if mr.get("status") == "FAILED":
                        failed += 1
                    rows.append({"algorithm": mr["method"], "robot": f"map {mr.get('kind', '')}".strip(),
                                 "status": mr["status"] if mr["status"] != "SKIPPED" else f"skipped: {mr.get('reason')}"})
            except Exception as e:   # recorded, never silently dropped
                failed += 1
                rows.append({"algorithm": "maps", "robot": "all", "status": f"FAILED: {type(e).__name__}: {e}"})
    (out / "summary.json").write_text(json.dumps(rows, indent=1) + "\n")
    f = lambda v, s=".3f": "—" if v is None else format(v, s)
    md = ["| algorithm | robot | status | ATE (m) | coverage | RPE 1 s (m / °) | path ratio | yaw ratio |",
          "|---|---|---|---|---|---|---|---|"]
    for x in rows:
        h = x.get("headline", {})
        md.append(f"| {x['algorithm']} | {x['robot']} | {x['status']} | {f(h.get('ate_rmse_m'))} | {f(h.get('coverage'), '.0%')} | "
                  f"{f(h.get('rpe_1s_m'))} / {f(h.get('rpe_1s_deg'), '.2f')} | {f(x.get('path_ratio'))} | {f(x.get('yaw_ratio'))} |")
    (out / "summary.md").write_text("\n".join(md) + "\n")
    print("\n".join(md))
    return 1 if failed or blocked else 0


if __name__ == "__main__":
    sys.exit(main(sys.argv[1]))
