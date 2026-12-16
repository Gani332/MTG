"""Team vs single-robot 3D coverage (S5 r1), same yardstick as coverage2d.py: the team reference
(gbp_team/3d/reference.ply: all robots' depth at MoCap poses). Structure recall @10 cm = share of the team reference's
occupied voxels with an occupied voxel of the map within 10 cm."""
import sys, numpy as np
from pathlib import Path
from scipy.spatial import cKDTree
C = Path(sys.argv[1])
def ply(p):
    lines = p.read_text().splitlines(); h = lines.index("end_header")
    return np.array([[float(v) for v in l.split()[:3]] for l in lines[h + 1:] if l.strip()])
ref = ply(C / "gbp_team/3d/reference.ply"); print(f"team reference: {len(ref)} occupied voxels")
maps = {"GBP team map": C / "gbp_team/3d/estimate.ply"}
robots = sorted(p.name[3:] for p in C.glob("st_agv*") if (p / "3d/estimate.ply").is_file())
for r in robots:
    maps[f"{r} alone, SLAM Toolbox"] = C / f"st_{r}/3d/estimate.ply"; maps[f"{r} alone, own reference"] = C / f"st_{r}/3d/reference.ply"
rows = []
print(f"{'map':45} {'struct recall@10cm':>18} {'voxels':>8}")
for k, p in maps.items():
    pts = ply(p); d, _ = cKDTree(pts).query(ref, distance_upper_bound=0.1001)
    rec = float(np.isfinite(d).mean()); rows.append((k, rec)); print(f"{k:45} {rec:18.1%} {len(pts):8d}")
if len(sys.argv) > 2:   # optional CSV: map, structure recall @10 cm
    import csv
    with open(sys.argv[2], "w", newline="") as f:
        w = csv.writer(f); w.writerow(["map", "struct_recall_10cm"]); w.writerows([(k, f"{a:.4f}") for k, a in rows])
for lab in ("own reference", "SLAM Toolbox"):
    rr = [r[1] for r in rows if lab in r[0]]
    if rr: print(f"one robot, {lab:34} mean recall {np.mean(rr):.1%} (best {max(rr):.1%}), n={len(rr)}")
