"""Team vs single-robot 2D coverage (S5 r1). Every map is scored against ONE common yardstick: the team reference
(gbp_team/2d/reference: all robots' scans at MoCap poses = the room as the whole team's lidars saw it).
  structure recall @10 cm: share of the team reference's occupied cells that the map reproduces within 10 cm
  known overlap:           share of the team reference's known (free or occupied) area that the map also knows
  known area:              m^2 the map claims as known (inflated by drift when the trajectory is wrong)
'own reference' rows = one robot's scans at MoCap poses: what that robot's lidar reached, before any estimation error."""
import sys, re, numpy as np
from pathlib import Path
from scipy.ndimage import binary_dilation
C = Path(sys.argv[1]); RES = 0.05
def load(stem):
    y = dict(re.findall(r"^(\w+):\s*(.*)$", stem.with_suffix(".yaml").read_text(), re.M))
    ox, oy = [float(v) for v in y["origin"].strip("[]").split(",")[:2]]
    raw = stem.with_suffix(".pgm").read_bytes(); parts = raw.split(maxsplit=4)
    w, h, img = int(parts[1]), int(parts[2]), np.frombuffer(parts[4], np.uint8).reshape(int(parts[2]), int(parts[1]))[::-1]
    occ = img <= 50; free = img >= 250      # trinary map_server: 0 occupied, 254 free, 205 unknown
    i0, j0 = int(round(ox / RES)), int(round(oy / RES))
    return i0, j0, occ, occ | free
def to_common(m, I0, J0, H, W):
    i0, j0, occ, known = m; o = np.zeros((H, W), bool); k = np.zeros((H, W), bool)
    r0, c0 = j0 - J0, i0 - I0; h, w = occ.shape
    rs, cs = max(r0, 0), max(c0, 0); re_, ce = min(r0 + h, H), min(c0 + w, W)
    o[rs:re_, cs:ce] = occ[rs - r0:re_ - r0, cs - c0:ce - c0]; k[rs:re_, cs:ce] = known[rs - r0:re_ - r0, cs - c0:ce - c0]
    return o, k
maps = {"team reference (all robots, MoCap poses)": C / "gbp_team/2d/reference", "GBP team map": C / "gbp_team/2d/estimate"}
robots = sorted(p.name[3:] for p in C.glob("st_agv*"))
for r in robots:
    maps[f"{r} alone, SLAM Toolbox"] = C / f"st_{r}/2d/estimate"; maps[f"{r} alone, own reference"] = C / f"st_{r}/2d/reference"
L = {k: load(v) for k, v in maps.items()}
I0 = min(m[0] for m in L.values()); J0 = min(m[1] for m in L.values())
W = max(m[0] + m[2].shape[1] for m in L.values()) - I0; H = max(m[1] + m[2].shape[0] for m in L.values()) - J0
G = {k: to_common(m, I0, J0, H, W) for k, m in L.items()}
ro, rk = G["team reference (all robots, MoCap poses)"]
disc = np.array([[abs(a) + 0 for a in range(-2, 3)]]) ; yy, xx = np.mgrid[-2:3, -2:3]; disc = (xx**2 + yy**2) <= 4
print(f"team reference: {ro.sum()} occupied cells, {rk.sum() * RES**2:.1f} m^2 known")
print(f"{'map':45} {'struct recall@10cm':>18} {'known overlap':>13} {'known m2':>9}")
rows = []
for k, (o, kn) in G.items():
    rec = (binary_dilation(o, disc) & ro).sum() / ro.sum(); ov = (kn & rk).sum() / rk.sum()
    rows.append((k, rec, ov, kn.sum() * RES**2)); print(f"{k:45} {rec:18.1%} {ov:13.1%} {kn.sum() * RES**2:9.1f}")
own = [r for r in rows if "own reference" in r[0]]; est = [r for r in rows if "SLAM Toolbox" in r[0]]
if len(sys.argv) > 2:   # optional CSV: map, structure recall @10 cm, known overlap, known m^2
    import csv
    with open(sys.argv[2], "w", newline="") as f:
        w = csv.writer(f); w.writerow(["map", "struct_recall_10cm", "known_overlap", "known_m2"])
        w.writerows([(k, f"{a:.4f}", f"{b:.4f}", f"{c:.2f}") for k, a, b, c in rows])
for lab, rr in (("one robot, own reference", own), ("one robot, SLAM Toolbox", est)):
    print(f"{lab:45} mean recall {np.mean([r[1] for r in rr]):.1%} (best {max(r[1] for r in rr):.1%}), mean known overlap {np.mean([r[2] for r in rr]):.1%} (best {max(r[2] for r in rr):.1%})")
