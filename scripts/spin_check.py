"""Fit the apparent pivot of S5 turns without using SLAM or the marker plate layout."""
import csv
import json
from pathlib import Path
import sys
import numpy as np

ROOT = Path(__file__).resolve().parents[1]


def turns(traces, gaps):
    # In a stationary spin, marker position z and heading a obey z + exp(ia)*pivot = centre.
    t, x, y, yaw = np.array(sorted(traces)).T
    grid = np.arange(t.min(), t.max(), .1)
    pos = np.interp(grid, t, x+1j*y)
    a = np.interp(grid, t, np.unwrap(yaw))
    velocity = np.convolve(np.diff(a),np.ones(5),mode="same")/.5
    good = (abs(velocity) > .30) & (abs(velocity) < 2.)
    for lo, hi in gaps:
        good &= (grid[:-1] > hi) | (grid[1:] < lo)
    for lo,hi in np.flatnonzero(np.diff(np.r_[False,good,False])).reshape(-1,2):
        if abs(a[hi]-a[lo]) < np.pi/4 or np.ptp(a[lo:hi+1]) > 2.15:
            continue
        z, r = pos[lo:hi+1], np.exp(1j*a[lo:hi+1])
        r = r-r.mean()
        arm = -np.vdot(r,z-z.mean())/np.vdot(r,r)
        rms = np.mean(abs(z-z.mean()+r*arm)**2)**.5
        yield (1000*arm.real+168, 1000*arm.imag, 1000*rms)


def main(results):
    registry = json.loads((ROOT/'publication/pipeline/robots.json').read_text())['robots']
    out = csv.writer(sys.stdout)
    out.writerow(['recording','robot','turns','forward_mm','lateral_mm','forward_registered_mm','forward_change_mm','median_fit_rms_mm'])
    with (ROOT/'catalogue/recordings.csv').open() as catalogue:
        for row in csv.DictReader(catalogue):
            if row['scenario'] != 'S5':
                continue
            truth = results/row['recording']/'truth'
            gaps = json.loads((truth/'gt_outages.json').read_text())
            traces = {r:[] for r in row['roster'].split()}
            with (truth/'truth_floor.csv').open() as stream:
                next(stream)
                for line in stream:
                    t,_,r,x,y,a = line.split(',')
                    traces[r].append((float(t),float(x),float(y),float(a)))
            for r, samples in traces.items():
                rotations = list(turns(samples, gaps['per_robot_gaps_epoch_s'][r]+gaps['fleet_windows_epoch_s']))
                if not rotations:
                    out.writerow([row['recording_id'],r,0]+['']*5)
                    continue
                x,y,rms = np.median(rotations,axis=0)
                original = 1000*registry[r]['lever_arm_from_pivot_m']['camera'][0]
                out.writerow([row['recording_id'],r,len(rotations),*[round(v,2) for v in (x,y,original,x-original,rms)]])


if __name__ == '__main__':
    main(Path(sys.argv[1]))
