#!/usr/bin/env python3
"""maps.py: the standard maps of a results root: a 2D occupancy grid (pipeline.occgrid, lidar) and a 3D voxel map
(pipeline.voxel3d, D455 depth) for every method, each scored against the same map built at MoCap poses.

  python3 -m pipeline.maps <results_root> [--inputs DIR] [--truth DIR] [--registry robots.json] [--out DIR]
                           [--methods a,b] [--kinds 2d,3d] [--jobs N]

Run automatically at the end of pipeline.run (cfg "maps": true by default) for the methods that run produced, so
every recording gets the same maps; the CLI rebuilds them for an existing results root.

- Methods: every folder of <results_root> (or --methods) holding <robot>/trajectory.tum, robot = agv<digits>. Other
  folders (inputs, truth, maps, *_stale*, ...) are ignored, so old copies never enter a map. The map always uses every
  robot present in the method folder, not only the robots of the current pipeline.run call.
- Alignment: one SE(2) for the team for shared-map methods (Swarm-SLAM with sharing, GTSAM, GBP, ADMM, MESA: a broken merge
  shows up as doubled walls); one per robot for everything else (independent maps).
- 3D needs inputs/<robot>/rgbd (pipeline.inputs depth export) for every robot of the method; otherwise the 3D map is
  skipped and the reason recorded (2D still runs: it needs only scans.npz).
- Output: <out>/<method>/{2d,3d}/ (occgrid.json/png, voxel3d.json/png, estimate/reference.ply), <out>/summary.md
  (map metrics table: precision/recall within 5 and 10 cm, occupied IoU, conflict rate, known area/volume) and <out>/maps.json,
  one row per map with status, alignment, robots and the headline metrics. Default <out> = <results_root>/maps.
- Each map is a separate process (voxel ray casting is memory-heavy); failures are recorded, never dropped.
"""
import argparse
import json
import re
import subprocess
import sys
import time
from concurrent.futures import ThreadPoolExecutor
from pathlib import Path

PUB = Path(__file__).resolve().parents[1]
REGISTRY = PUB / "pipeline" / "robots.json"
ROBOT = re.compile(r"^agv\d+$")
SKIP = {"inputs", "truth", "maps", "truth_extract", "logs", "configs"}


def team_method(name):
    """Shared-map methods: one team alignment."""
    n = name.lower()
    return n in ("swarmslam_on", "swarm_slam_on") or n.startswith(("gbp", "admm", "mesa", "gtsam"))


def method_robots(mdir):
    return sorted(p.name for p in Path(mdir).iterdir() if ROBOT.match(p.name) and (p / "trajectory.tum").is_file())


def find_methods(root):
    out = []
    for p in sorted(Path(root).iterdir()):
        if p.is_dir() and p.name not in SKIP and "_stale" not in p.name and method_robots(p):
            out.append(p.name)
    return out


DIVERGED_FACTOR = 10.0   # sanity bound only: diverged runs seen so far exceed the arena by 1e3-1e15 times


def diverged(mdir, robots, truth):
    """Robots whose trajectory is non-finite or spans more than DIVERGED_FACTOR x the diagonal of the area all
    robots' truth covers. A map of such a trajectory would need an astronomically large grid; it is reported, not
    built. Normal results (drift included) stay far below the bound."""
    import numpy as np
    from pipeline import evaluate as E
    pts = []
    for r in robots:
        try:
            pts.append(E.load_truth(Path(truth), r)[1])
        except Exception:
            pass
    ref = float(np.hypot(*np.ptp(np.vstack(pts), axis=0))) if pts else 0.0
    bad = {}
    for r in robots:
        try:
            a = np.loadtxt(Path(mdir) / r / "trajectory.tum", comments="#", ndmin=2)
        except Exception as e:
            bad[r] = f"unreadable trajectory ({type(e).__name__})"; continue
        if a.size == 0 or not np.isfinite(a[:, 1:4]).all():
            bad[r] = "non-finite or empty trajectory"; continue
        span = float(np.hypot(*np.ptp(a[:, 1:3], axis=0)))
        if ref > 0 and span > DIVERGED_FACTOR * ref:
            bad[r] = f"trajectory spans {span:.3g} m vs truth area diagonal {ref:.1f} m"
    return bad


def _one(job):
    kind, mdir, robots, align, inputs, truth, registry, dest = job
    mod = "occgrid" if kind == "2d" else "voxel3d"
    dest.mkdir(parents=True, exist_ok=True)
    cmd = [sys.executable, "-m", f"pipeline.{mod}", str(mdir), str(inputs), str(truth), "--robots", ",".join(robots),
           "--align", align, "--registry", str(registry), "--out", str(dest)]
    t0 = time.time()
    p = subprocess.run(cmd, cwd=str(PUB), capture_output=True, text=True)
    (dest.parent / f"{kind}.log").write_text(p.stdout + p.stderr)
    row = {"method": mdir.name, "kind": kind, "align": align, "robots": robots, "seconds": round(time.time() - t0, 1)}
    js = dest / ("occgrid.json" if kind == "2d" else "voxel3d.json")
    if p.returncode == 0 and js.is_file():
        r = json.loads(js.read_text())
        row.update(status=r.get("status", "ok"), **{k: r.get(k) for k in (
            "robots_used", "robots_excluded", "occupied_iou", "occupied_precision", "occupied_recall",
            "conflict_rate", "known_agreement", "known_area_m2", "known_volume_m3", "occupied_cells",
            "occupied_voxels", "floor_check") if k in r})
    else:
        row.update(status="FAILED", error=(p.stdout + p.stderr).strip().splitlines()[-1:] or ["no output"])
    return row


def build(root, inputs=None, truth=None, registry=REGISTRY, out=None, methods=None, kinds=("2d", "3d"), jobs=4,
          log=print):
    root = Path(root)
    inputs, truth = Path(inputs or root / "inputs"), Path(truth or root / "truth")
    out = Path(out or root / "maps")
    methods = methods or find_methods(root)
    todo, rows, dropped = [], [], {}
    for m in methods:
        mdir = root / m
        robots = method_robots(mdir) if mdir.is_dir() else []
        if not robots:
            rows.append({"method": m, "status": "SKIPPED", "reason": "no robot trajectories"}); continue
        align = "team" if team_method(m) else "robot"
        bad = diverged(mdir, robots, truth)
        if bad and (align == "team" or len(bad) == len(robots)):
            for kind in kinds:   # one shared map: any diverged robot breaks it
                rows.append({"method": m, "kind": kind, "status": "SKIPPED", "reason": "diverged: " + "; ".join(
                    f"{r} {why}" for r, why in sorted(bad.items()))})
            continue
        if bad:   # per-robot maps: drop only the diverged robots, and say so
            robots = [r for r in robots if r not in bad]
            dropped[m] = bad
        for kind in kinds:
            if kind == "3d":
                missing = [r for r in robots if not (inputs / r / "rgbd").is_dir()]
                if missing:
                    rows.append({"method": m, "kind": "3d", "status": "SKIPPED",
                                 "reason": f"no depth export (inputs/<robot>/rgbd) for {','.join(missing)}"})
                    continue
            todo.append((kind, mdir, robots, align, inputs, truth, Path(registry), out / m / kind))
    log(f"[maps] {len(todo)} maps for {len(methods)} methods -> {out}")
    with ThreadPoolExecutor(max_workers=max(1, int(jobs))) as ex:
        for row in ex.map(_one, todo):
            if row["method"] in dropped:
                row["diverged_excluded"] = dropped[row["method"]]
            log(f"[maps] {row['method']} {row['kind']} {row['status']}")
            rows.append(row)
    out.mkdir(parents=True, exist_ok=True)
    (out / "maps.json").write_text(json.dumps(rows, indent=1, default=str) + "\n")
    (out / "summary.md").write_text(summary_md(rows))
    return rows


def summary_md(rows):
    """Map metrics table: one row per method and map kind (estimate vs the same data at MoCap poses)."""
    f = lambda v, s=".1%": "—" if v is None else format(v, s)
    g = lambda d, k: (d or {}).get(k) if isinstance(d, dict) else None
    md = ["| method | map | align | robots | precision 5 cm | recall 5 cm | precision 10 cm | recall 10 cm | "
          "occupied IoU | conflict | known area / volume (est / ref) | status |",
          "|---|---|---|---|---|---|---|---|---|---|---|---|"]
    for r in sorted(rows, key=lambda x: (x.get("kind") or "", x.get("method") or "")):
        known = r.get("known_area_m2") or r.get("known_volume_m3")
        unit = "m²" if r.get("known_area_m2") else "m³"
        ks = "—" if not isinstance(known, dict) else f"{known.get('estimate', 0):.0f} / {known.get('reference', 0):.0f} {unit}"
        st = r.get("status")
        if st == "SKIPPED":
            st = f"skipped: {r.get('reason')}"
        elif st == "FAILED":
            st = f"FAILED: {(r.get('error') or [''])[-1][:80]}"
        md.append(f"| {r.get('method')} | {r.get('kind', '—')} | {r.get('align', '—')} | "
                  f"{len(r.get('robots_used') or r.get('robots') or [])} | "
                  f"{f(g(r.get('occupied_precision'), 'within_5cm'))} | {f(g(r.get('occupied_recall'), 'within_5cm'))} | "
                  f"{f(g(r.get('occupied_precision'), 'within_10cm'))} | {f(g(r.get('occupied_recall'), 'within_10cm'))} | "
                  f"{f(r.get('occupied_iou'), '.3f')} | {f(r.get('conflict_rate'))} | {ks} | {st} |")
    return "\n".join(md) + "\n"


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("root", type=Path)
    ap.add_argument("--inputs", type=Path); ap.add_argument("--truth", type=Path)
    ap.add_argument("--registry", type=Path, default=REGISTRY); ap.add_argument("--out", type=Path)
    ap.add_argument("--methods"); ap.add_argument("--kinds", default="2d,3d"); ap.add_argument("--jobs", type=int, default=4)
    a = ap.parse_args(argv)
    rows = build(a.root, a.inputs, a.truth, a.registry, a.out, a.methods.split(",") if a.methods else None,
                 tuple(a.kinds.split(",")), a.jobs)
    bad = [r for r in rows if r.get("status") == "FAILED"]
    print(f"[maps] {len(rows)} rows, {len(bad)} failed")
    return 1 if bad else 0


if __name__ == "__main__":
    sys.exit(main())
