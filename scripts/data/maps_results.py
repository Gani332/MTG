#!/usr/bin/env python3
"""maps_results.py RESULTS_DIR [OUT_CSV]: one CSV of every map score in a results tree.

Reads every <recording>/maps/maps.json written by pipeline.maps and writes one row per recording x method x 2d/3d
(default RESULTS_DIR/maps_results.csv). Nothing is re-scored. f1_10cm is the harmonic mean of the occupied-cell
precision and recall within 10 cm; built is the modification time of the method's map file.
"""
import csv
import json
import sys
import time
from pathlib import Path

COLS = ["path", "built", "method", "kind", "align", "status", "n_robots_used", "robots_excluded", "occupied_iou",
        "precision_5cm", "precision_10cm", "recall_5cm", "recall_10cm", "f1_10cm", "conflict_rate", "known_agreement",
        "known_area_est_m2", "known_area_ref_m2", "known_volume_est_m3", "known_volume_ref_m3", "seconds"]


def stamp(path):
    return time.strftime("%Y-%m-%d %H:%M", time.localtime(path.stat().st_mtime))


def rows(root):
    for f in sorted(root.glob("*/*/maps/maps.json")) + sorted(root.glob("*/*/*/maps/maps.json")):
        rel = f.parent.parent.relative_to(root).as_posix()
        for x in json.loads(f.read_text()):
            mf = f.parent / x["method"] / x["kind"] / ("occgrid.json" if x["kind"] == "2d" else "voxel3d.json")
            p, r = x.get("occupied_precision") or {}, x.get("occupied_recall") or {}
            ka, kv = x.get("known_area_m2") or {}, x.get("known_volume_m3") or {}
            P, Q = p.get("within_10cm"), r.get("within_10cm")
            yield dict(path=rel, built=stamp(mf if mf.exists() else f), method=x["method"], kind=x["kind"],
                       align=x.get("align"), status=x["status"], n_robots_used=len(x.get("robots_used") or []),
                       robots_excluded=";".join(f"{k}:{v}" for k, v in (x.get("robots_excluded") or {}).items()),
                       occupied_iou=x.get("occupied_iou"), precision_5cm=p.get("within_5cm"), precision_10cm=P,
                       recall_5cm=r.get("within_5cm"), recall_10cm=Q,
                       f1_10cm=(2 * P * Q / (P + Q) if P and Q else None), conflict_rate=x.get("conflict_rate"),
                       known_agreement=x.get("known_agreement"), known_area_est_m2=ka.get("estimate"),
                       known_area_ref_m2=ka.get("reference"), known_volume_est_m3=kv.get("estimate"),
                       known_volume_ref_m3=kv.get("reference"), seconds=x.get("seconds"))


def main(argv):
    if len(argv) not in (2, 3):
        raise SystemExit(__doc__)
    root = Path(argv[1])
    out = Path(argv[2]) if len(argv) == 3 else root / "maps_results.csv"
    table = list(rows(root))
    with out.open("w", newline="") as fh:
        w = csv.DictWriter(fh, COLS)
        w.writeheader()
        w.writerows(table)
    status = {}
    for x in table:
        status[x["status"]] = status.get(x["status"], 0) + 1
    print(f"{out}: {len(table)} rows from {len({x['path'] for x in table})} recordings; status {status}")


if __name__ == "__main__":
    main(sys.argv)
