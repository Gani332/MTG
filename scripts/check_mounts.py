"""Check planar offsets against relative visual motion. Diagnostic only, never writes calibration."""
import argparse
import csv
import json
import sys
from pathlib import Path

import numpy as np
from scipy.optimize import least_squares

BASE = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(BASE/'publication'))
from pipeline import evaluate as ev, tum


def motion(t, xy, yaw, query, max_gap):
    end = np.clip(np.searchsorted(t, query), 1, len(t)-1)
    good = (t[end]-t[end-1] <= max_gap) & (query >= t[0]) & (query <= t[-1])
    p = np.interp(query, t, xy[:, 0]) + 1j*np.interp(query, t, xy[:, 1])
    a = np.interp(query, t, np.unwrap(yaw))
    return np.diff(p)*np.exp(-1j*a[:-1]), np.diff(a), good[1:] & good[:-1]


def estimate(camera, marker, valid):
    # Relative motion identity: dp_marker + (R_turn - I) lever = R_mount dp_camera
    cm, ca, cg = camera
    mm, ma, mg = marker
    agree = np.abs(np.angle(np.exp(1j*(ca-ma)))) < np.radians(3)
    select = valid & cg & mg & agree & ((np.abs(ma) > .45) | (np.abs(mm) > .15))
    turns = int(np.sum(select & (np.abs(ma) > .45)))
    if turns < 4 or np.sum(select & (np.abs(ma) < .15)) < 4:
        return None

    def errors(x):
        lever = x[0]+1j*x[1]
        residual = mm + np.expm1(1j*ma) * lever - np.exp(1j*x[2])*cm
        return np.column_stack((residual.real[select],residual.imag[select])).ravel()

    fit = least_squares(errors, [0., 0., 0.], loss='soft_l1', f_scale=.01)
    if not fit.success or np.linalg.cond(fit.jac) > 100:
        return None
    return fit.x, turns, int(select.sum())


def run(run_dir, robots, method, stride):
    truth = run_dir/'truth'
    t0, t1 = ev.window(truth)
    query = np.arange(t0, t1, int(stride*1e9))
    for robot in robots:
        t, p, q, meta = tum.read(run_dir/'per_robot'/method/robot)
        xy, yaw, _ = ev.planarise(t, p, q, meta)
        cam = motion(t, xy, yaw, query, 250000000)
        gt = motion(*ev.load_truth(truth, robot), query, 250000000)
        valid = np.ones(len(query)-1, bool)
        for lo, hi in ev.outages(truth, robot):
            valid &= (query[1:] < lo) | (query[:-1] >= hi)
        yield robot, estimate(cam, gt, valid)


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('results', type=Path)
    parser.add_argument('--stride', type=float, default=4., choices=[2., 4., 6.])
    args = parser.parse_args()
    registry = json.loads((BASE/'publication/pipeline/robots.json').read_text())['robots']
    out = csv.writer(sys.stdout)
    out.writerow(['recording', 'robot', 'method', 'turns', 'intervals', 'x_mm', 'y_mm', 'yaw_deg', 'offset_difference_mm'])
    with (BASE/'catalogue/recordings.csv').open() as f:
        for row in csv.DictReader(f):
            if row['date'] != '2026-12-10':
                continue
            for method in ('orbslam3', 'rtabmap_vo'):
                for r, fit in run(args.results/row['recording'], ['agv100','agv103'], method, args.stride):
                    if fit is None:
                        out.writerow([row['recording_id'],r,method]+['']*6)
                        continue
                    x, turns, count = fit
                    ref = registry[r]['lever_arm_from_pivot_m']['camera']
                    diff = np.linalg.norm(x[:2]-ref)*1000
                    out.writerow([row['recording_id'],r,method,turns,count]+[
                        round(v,3) for v in (1000*x[0],1000*x[1],np.degrees(x[2]),diff)])
