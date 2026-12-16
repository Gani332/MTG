#!/usr/bin/env python3
"""Re-express a run's MoCap truth heading with the plate-geometry forward offsets in the robot registry.

    python3 scripts/data/correct_truth_yaw.py TRUTH_DIR --used USED.json [--out OUT_DIR]

TRUTH_DIR holds truth_raw.csv / truth_floor.csv (clock_s, scenario_s, slot, x_m, y_m, yaw_rad), whose yaw is the Motive
rigid-body yaw plus the forward_yaw_offset_deg the run used. USED.json is a supervisor manifest
({"config": {"robots": [{"name", "forward_yaw_offset_deg"}]}}) or a plain {"agv105": -177.0, ...} map.

For every robot with a plate offset in publication/pipeline/robots.json (mocap_forward_yaw_offset_deg), yaw is rotated
by (plate offset - used offset). Positions are untouched: the marker centroid does not depend on the heading.
Robots without a plate offset keep their yaw. Writes the corrected CSVs (to OUT_DIR, or in place with the originals
kept as *_yaw_as_recorded.csv) and yaw_correction.json with the per-robot change.
"""
import argparse
import csv
import json
import math
import shutil
from pathlib import Path

REG = Path(__file__).resolve().parents[2] / "publication/pipeline/robots.json"


def used_offsets(path):
    d = json.loads(Path(path).read_text())
    if "config" in d:
        return {r["name"]: float(r["forward_yaw_offset_deg"]) for r in d["config"]["robots"]}
    return {k: float(v) for k, v in d.items()}


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("truth", type=Path); ap.add_argument("--used", type=Path, required=True); ap.add_argument("--out", type=Path)
    a = ap.parse_args(argv)
    reg = json.loads(REG.read_text())["robots"]
    used = used_offsets(a.used)
    delta = {}
    for r, v in reg.items():
        plate = v.get("mocap_forward_yaw_offset_deg")
        if plate is not None and r in used:
            delta[r] = math.remainder(plate - used[r], 360.0)
    out = a.out or a.truth
    out.mkdir(parents=True, exist_ok=True)
    if (out / "yaw_correction.json").exists():
        raise SystemExit(f"{out} already corrected (yaw_correction.json exists)")
    for name in ("truth_raw.csv", "truth_floor.csv"):
        src = a.truth / name
        if not src.is_file():
            continue
        if out == a.truth:
            keep = a.truth / name.replace(".csv", "_yaw_as_recorded.csv")
            shutil.copy2(src, keep); src = keep
        with open(src, newline="") as f, open(out / name, "w", newline="") as g:
            rd = csv.DictReader(f); wr = csv.DictWriter(g, fieldnames=rd.fieldnames); wr.writeheader()
            for row in rd:
                d = delta.get(row["slot"])
                if d:
                    row["yaw_rad"] = f"{math.remainder(float(row['yaw_rad']) + math.radians(d), 2 * math.pi):.6f}"
                wr.writerow(row)
    for name in ("evaluation_window.json", "s4_timing_recheck.json", "gt_outages.json", "floor_plane.json"):
        if out != a.truth and (a.truth / name).is_file():
            shutil.copy2(a.truth / name, out / name)
    (out / "yaw_correction.json").write_text(json.dumps({
        "what": "truth yaw rotated by (plate-geometry forward offset - offset used by the run), per robot",
        "registry": "publication/pipeline/robots.json mocap_forward_yaw_offset_deg",
        "used_offsets_deg": used, "delta_deg": {r: round(d, 3) for r, d in delta.items()},
        "unchanged": sorted(set(used) - set(delta))}, indent=1) + "\n")
    print(json.dumps({r: round(d, 2) for r, d in delta.items()}))


if __name__ == "__main__":
    main()
