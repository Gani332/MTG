"""Per robot pair: seconds of MoCap co-visibility opportunity vs seconds with raw AprilTag detections of the other robot.
Opportunity second: A within RMAX of B and B within +-HFOV of A's heading (either direction). Detection second: A saw tag id=B (or B saw A).
Also reports the truth bearing of detected robots (sanity: heading convention / clock alignment)."""
import sys, json, csv, math, itertools, collections, numpy as np
F = sys.argv[1]; RMAX = float(sys.argv[2]) if len(sys.argv) > 2 else 2.5; HFOV = math.radians(43)
T = collections.defaultdict(list)
for r in csv.DictReader(open(f"{F}/truth/truth_floor.csv")):
    T[r["slot"]].append((float(r["clock_s"]), float(r["x_m"]), float(r["y_m"]), float(r["yaw_rad"])))
T = {k: np.array(sorted(v)) for k, v in T.items()}
win = json.load(open(f"{F}/truth/evaluation_window.json"))
robots = sorted(T)
t0 = max(T[r][0, 0] for r in robots); t1 = min(T[r][-1, 0] for r in robots)
grid = np.arange(t0, t1, 0.1)
P = {}
for r in robots:
    a = T[r]; P[r] = np.stack([np.interp(grid, a[:, 0], a[:, 1]), np.interp(grid, a[:, 0], a[:, 2]),
                              np.interp(grid, a[:, 0], np.unwrap(a[:, 3]))], 1)
def sees(a, b):
    d = P[b][:, :2] - P[a][:, :2]; rng = np.hypot(d[:, 0], d[:, 1])
    brg = (np.arctan2(d[:, 1], d[:, 0]) - P[a][:, 2] + np.pi) % (2 * np.pi) - np.pi
    return (rng < RMAX) & (np.abs(brg) < HFOV), rng, brg
opp = {}
for a, b in itertools.permutations(robots, 2):
    m, _, _ = sees(a, b); opp[(a, b)] = set(np.floor(grid[m]).astype(int))
det = collections.defaultdict(set); brgs = []
for a in robots:
    try: fh = open(f"{F}/inputs/{a}/apriltags.jsonl")
    except FileNotFoundError: continue
    for line in fh:
        j = json.loads(line)
        for d in j["detections"]:
            b = f"agv{d['id']}"
            if b in P and b != a:
                t = j["host_stamp_ns"] * 1e-9; det[(a, b)].add(int(t))
                i = np.searchsorted(grid, t)
                if 0 < i < len(grid):
                    v = P[b][i, :2] - P[a][i, :2]
                    brgs.append(math.degrees((math.atan2(v[1], v[0]) - P[a][i, 2] + math.pi) % (2 * math.pi) - math.pi))
                    brgs[-1] = (brgs[-1], float(np.hypot(*v)))
out = {"robots": robots, "dur_s": t1 - t0, "pairs": {}}
for a, b in itertools.combinations(robots, 2):
    o = opp[(a, b)] | opp[(b, a)]; d = det[(a, b)] | det[(b, a)]
    out["pairs"][f"{a}-{b}"] = [len(o), len(d), len(d & o)]
if brgs:
    B = np.array(brgs); out["det_bearing_deg_p5_50_95"] = np.percentile(B[:, 0], [5, 50, 95]).round(1).tolist()
    out["det_range_m_p5_50_95"] = np.percentile(B[:, 1], [5, 50, 95]).round(2).tolist()
print(json.dumps(out))
