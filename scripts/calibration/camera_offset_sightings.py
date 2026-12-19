"""Camera offsets from robot-to-robot sightings of the AprilTag boxes (no SLAM output, no scored trajectory).

    python3 scripts/calibration/camera_offset_sightings.py <cleaned recording folder> [--fixed] robot:fwd,lat ...

The folder must hold truth/truth_floor.csv, truth/gt_outages.json and inputs/<robot>/apriltags.jsonl, as every
cleaned recording on the data store does.

Used for the marker layouts whose Motive definition was not exported (registry mocap_assets notes). Each robot carries
its tag box at a fixed position relative to its camera. When observer O sees target T's box centre q (colour optical
frame; the camera is mounted upside down: forward = z, left = +x), the MoCap poses of both robots give
  p_T + R_T k_T = p_O + R_O (k_O + L + R(psi_O) q),  L = CAD box-centre -> colour lens offset.
Unknowns per robot: k (box centre in the MoCap body frame, 2) and psi (a small camera yaw, 1), solved jointly,
linearised in psi, with IRLS (Huber at 3 cm) and a block bootstrap for the spread. Camera (registry convention, CAD)
= k + (42, -0.9) mm. Only sightings with depth-based range, reprojection <= 1 px, range <= 4 m and both robots slow
(|w| < SLOW_W rad/s, v < SLOW_V m/s) are used, outside flagged reference gaps.

Planar motion cannot separate a common forward shift of every robot from a per-session depth-range error, so hold
robots with a plate fit fixed (robot:fwd,lat in mm; the release used agv112:45.6,-4.5 agv114:38.4,-4.5
agv111:52.8,9.9). Withholding each of them in turn recovered its offset to within 1-5 mm. The per-recording
estimates behind the registry values are in calibration/mocap/camera_offset_sightings.csv.
"""
import csv, json, sys, math, os
import numpy as np
LENS = np.array([0.042, 0.0115])   # box centre -> colour lens: 42 mm forward (CAD), 11.5 mm left (D455 RGB, upside down)
SLOW_W, SLOW_V = float(os.environ.get('SLOW_W', 0.30)), float(os.environ.get('SLOW_V', 0.25))

def load(rec):
    tr = {}
    with open(f"{rec}/truth/truth_floor.csv") as f:
        for d in csv.DictReader(f):
            tr.setdefault(d['slot'], []).append((float(d['clock_s']), float(d['x_m']), float(d['y_m']), float(d['yaw_rad'])))
    gaps = json.load(open(f"{rec}/truth/gt_outages.json"))
    out = {}
    for r, a in tr.items():
        a = np.array(sorted(a)); yu = np.unwrap(a[:,3])
        g = gaps['per_robot_gaps_epoch_s'].get(r, []) + gaps['fleet_windows_epoch_s']
        out[r] = (a, yu, g)
    return out

def state(T, t):
    a, yu, g = T
    if t < a[0,0] + 0.5 or t > a[-1,0] - 0.5 or any(lo - 0.3 < t < hi + 0.3 for lo, hi in g): return None
    x = np.interp(t, a[:,0], a[:,1]); y = np.interp(t, a[:,0], a[:,2]); th = np.interp(t, a[:,0], yu)
    dt = 0.3
    w = (np.interp(t+dt, a[:,0], yu) - np.interp(t-dt, a[:,0], yu)) / (2*dt)
    v = math.hypot(np.interp(t+dt, a[:,0], a[:,1]) - np.interp(t-dt, a[:,0], a[:,1]), np.interp(t+dt, a[:,0], a[:,2]) - np.interp(t-dt, a[:,0], a[:,2])) / (2*dt)
    if abs(w) > SLOW_W or v > SLOW_V: return None
    return x, y, th

def rows(rec, tr):
    out = []; seen = set()
    robots = sorted(tr)
    for O in robots:
        p = f"{rec}/inputs/{O}/apriltags.jsonl"
        if not os.path.exists(p): continue
        for l in open(p):
            d = json.loads(l); t = d[os.environ.get('STAMP', 'camera') + '_stamp_ns'] * 1e-9
            for det in d['detections']:
                i = det['id']
                if not (100 <= i <= 199): continue
                T = f"agv{i}"
                if T not in tr or T == O: continue
                q = det['pose']
                if q.get('range_source') != 'depth' or q.get('depth_valid_frac', 0) < 0.5 or q['reproj_px'] > 1.0 or q['range_m'] > 4.0: continue
                so, st = state(tr[O], t), state(tr[T], t)
                if so is None or st is None: continue
                key = (O, T, round(so[0], 2), round(so[1], 2), round(st[0], 2), round(st[1], 2))
                if key in seen: continue
                seen.add(key)
                cx, cy, cz = q['cube_centre_cam_m']
                out.append((O, T, *so, *st, cz, cx))
    return out

def solve(R, fixed):
    robots = sorted({r[0] for r in R} | {r[1] for r in R})
    free = [r for r in robots if r not in fixed]
    ix = {r: i for i, r in enumerate(free)}; nk = 2*len(free); npsi = len(robots); pi = {r: nk + i for i, r in enumerate(robots)}
    n = len(R); A = np.zeros((2*n, nk + npsi)); b = np.zeros(2*n)
    for j, (O, T, xo, yo, to, xt, yt, tt, qf, ql) in enumerate(R):
        Ro = np.array([[math.cos(to), -math.sin(to)], [math.sin(to), math.cos(to)]])
        Rt = np.array([[math.cos(tt), -math.sin(tt)], [math.sin(tt), math.cos(tt)]])
        q = np.array([qf, ql]); qp = np.array([-ql, qf])
        rhs = np.array([xo - xt, yo - yt]) + Ro @ (LENS + q)
        # R_T k_T - R_O k_O - psi_O R_O qp = rhs
        if T in ix: A[2*j:2*j+2, 2*ix[T]:2*ix[T]+2] += Rt
        else: rhs -= Rt @ fixed[T]
        if O in ix: A[2*j:2*j+2, 2*ix[O]:2*ix[O]+2] -= Ro
        else: rhs += Ro @ fixed[O]
        A[2*j:2*j+2, pi[O]] = -(Ro @ qp)
        b[2*j:2*j+2] = rhs
    wts = np.ones(2*n)
    for _ in range(10):
        sol, *_ = np.linalg.lstsq(A * wts[:, None], b * wts, rcond=None)
        r = b - A @ sol
        rr = np.repeat(np.hypot(r[0::2], r[1::2]), 2)
        wts = np.sqrt(np.minimum(1.0, 0.03 / np.maximum(rr, 1e-9)))   # Huber at 3 cm
    res = np.hypot(r[0::2], r[1::2])
    k = {r: sol[2*ix[r]:2*ix[r]+2] for r in free}; k.update(fixed)
    psi = {r: sol[pi[r]] for r in robots}
    return k, psi, res, robots

if __name__ == '__main__':
    rec = sys.argv[1]; fixed = {}
    for a in sys.argv[2:]:
        if ':' in a and a != '--fixed':
            r, v = a.split(':'); f, l = map(float, v.split(',')); fixed[r] = np.array([f - 42.0, l + 0.9]) / 1000
    tr = load(rec); R = rows(rec, tr)
    k, psi, res, robots = solve(R, fixed)
    # bootstrap over observer-target-time blocks
    rng = np.random.default_rng(0); idx = np.arange(len(R)); blocks = np.array_split(idx, max(10, len(R)//30)); bs = {r: [] for r in robots}
    for _ in range(60):
        pick = np.concatenate([blocks[i] for i in rng.integers(0, len(blocks), len(blocks))])
        kb, *_ = solve([R[i] for i in pick], fixed)
        for r in robots:
            if r in kb: bs[r].append(kb[r])
    cnt = {r: (sum(1 for x in R if x[1] == r), sum(1 for x in R if x[0] == r)) for r in robots}
    print(f"[{os.environ.get('STAMP','camera')} w<{SLOW_W} v<{SLOW_V}] {rec.split('/')[-2]}/{rec.split('/')[-1]}: {len(R)} sightings, median residual {1000*np.median(res):.0f} mm")
    for r in robots:
        cam = 1000*k[r] + np.array([42.0, -0.9]); sd = 1000*np.std(np.array(bs[r]), axis=0) if bs[r] else [0, 0]
        tag = ' (fixed)' if r in fixed else ''
        print(f"   {r}: camera fwd {cam[0]:6.1f} ±{sd[0]:4.1f}  lat {cam[1]:6.1f} ±{sd[1]:4.1f} mm | seen {cnt[r][0]:4d} / saw {cnt[r][1]:4d} | cam yaw {math.degrees(psi[r]):+.2f}°{tag}")
