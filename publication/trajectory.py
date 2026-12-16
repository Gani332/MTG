"""Associate planar metre/radian poses without extrapolating or bridging gaps."""
from bisect import bisect_left
import math

from score import score


def timed(rows):
    rows = list(rows)
    times = [row[0] for row in rows]
    if any(a >= b for a, b in zip(times, times[1:])):
        raise ValueError("trajectory timestamps repeat or go backwards")
    return times, rows


def nearest(track, t, tolerance, invalid=()):
    times, rows = track
    i = bisect_left(times, t)
    nearby = [j for j in (i-1, i) if 0 <= j < len(times) and abs(times[j] - t) <= tolerance]
    nearby = [j for j in nearby if not any(min(times[j], t) < b and max(times[j], t) >= a
                                          for a, b in invalid)]
    if not nearby or not times[0] <= t <= times[-1]:
        return None
    return rows[min(nearby, key=lambda j: abs(times[j]-t))]


def delta_angle(a, b):
    return math.atan2(math.sin(a-b), math.cos(a-b))


def relative(a, b):
    c, s = math.cos(a[3]), math.sin(a[3])
    x, y = b[1]-a[1], b[2]-a[2]
    return c*x+s*y, -s*x+c*y, delta_angle(b[3], a[3])


def evaluate(robot, reference, estimate, window, invalid, tolerance):
    start, end = window
    reference = timed(reference)
    timed(estimate)
    estimate = timed(row for row in estimate if start <= row[0] < end)
    tol = tolerance
    samples = []
    paired = []
    masked = []
    gt_present = 0
    # A common 10 Hz grid gives each time point equal weight, including gaps.
    for t in range(start, end, 100_000_000):
        bad = any(a <= t < b for a, b in invalid)
        gt = nearest(reference, t, tol, invalid) if not bad else None
        odom = nearest(estimate, t, tol) if gt else None
        masked.append(not gt)
        if gt:
            gt_present += 1
            samples.append({"robot": robot, "t_ns": t, "gt_xy": list(gt[1:3]),
                            "est_xy": list(odom[1:3]) if odom else None})
        paired.append((gt, odom))
    xy, angles = [], []
    for i in range(max(0, len(paired)-10)):
        segment = paired[i:i+11]
        if any(gt is None or odom is None for gt, odom in segment):
            continue
        g0, e0 = segment[0]
        g1, e1 = segment[-1]
        a, b = relative(g0, g1), relative(e0, e1)
        xy.append((a[0]-b[0])**2+(a[1]-b[1])**2)
        angles.append(delta_angle(a[2], b[2])**2)
    result = score(samples) if samples else {"gt_samples": 0, "matched_samples": 0,
        "sample_coverage": None, "eligible_robots": 1, "represented_robots": 0, "planar_ate_rmse_m": None}
    result.update(grid_samples=len(masked), gt_grid_coverage=gt_present/len(masked),
                  rpe_pairs=len(xy), rpe_1s_rmse_m=math.sqrt(sum(xy)/len(xy)) if xy else None,
                  rpe_1s_rmse_deg=math.degrees(math.sqrt(sum(angles)/len(angles))) if angles else None)
    return result
