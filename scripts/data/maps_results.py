#!/usr/bin/env python3
"""14 Dec: one CSV of every final map score: results_final/maps_results.csv (one row per recording x method x 2d/3d),
read from results_final/<rel>/maps/maps.json (pipeline.maps output, frozen code). Nothing is re-scored."""
import csv, json, sys, time
from pathlib import Path
sys.path.insert(0, str(Path(__file__).parent))
import merge_final as m

R = Path("/Volumes/LaCie/ORKAR-Data/results_final")
cols = ["rec", "path", "built", "method", "kind", "align", "status", "n_robots_used", "robots_excluded", "occupied_iou",
        "precision_5cm", "precision_10cm", "recall_5cm", "recall_10cm", "conflict_rate", "known_agreement",
        "known_area_est_m2", "known_area_ref_m2", "known_volume_est_m3", "known_volume_ref_m3", "seconds"]
rows, missing = [], []
for rec, rel in m.PATHS.items():
    f = R / rel / "maps" / "maps.json"
    if not f.exists():
        missing.append(rec); continue
    built = time.strftime("%Y-%m-%d %H:%M", time.localtime(f.stat().st_mtime))
    for x in json.loads(f.read_text()):
        p, r = x.get("occupied_precision") or {}, x.get("occupied_recall") or {}
        ka, kv = x.get("known_area_m2") or {}, x.get("known_volume_m3") or {}
        rows.append(dict(rec=rec, path=rel, built=built, method=x["method"], kind=x["kind"], align=x.get("align"),
                         status=x["status"], n_robots_used=len(x.get("robots_used") or []),
                         robots_excluded=";".join(f"{k}:{v}" for k, v in (x.get("robots_excluded") or {}).items()),
                         occupied_iou=x.get("occupied_iou"), precision_5cm=p.get("within_5cm"),
                         precision_10cm=p.get("within_10cm"), recall_5cm=r.get("within_5cm"),
                         recall_10cm=r.get("within_10cm"), conflict_rate=x.get("conflict_rate"),
                         known_agreement=x.get("known_agreement"), known_area_est_m2=ka.get("estimate"),
                         known_area_ref_m2=ka.get("reference"), known_volume_est_m3=kv.get("estimate"),
                         known_volume_ref_m3=kv.get("reference"), seconds=x.get("seconds")))
out = R / "maps_results.csv"
with out.open("w", newline="") as fh:
    w = csv.DictWriter(fh, cols); w.writeheader(); w.writerows(rows)
st = {}
for x in rows:
    st[x["status"]] = st.get(x["status"], 0) + 1
print(f"{out}: {len(rows)} rows from {len(m.PATHS) - len(missing)} recordings; status {st}; missing {missing or 'none'}")
