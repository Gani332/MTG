"""Planar metric team trajectory score. Input is time-associated, in metres.

Each input row is one eligible GT sample in a common world frame. Missing
estimates must remain null. Caller supplies one connected map at a time.
"""
import argparse
import json
import math
from pathlib import Path


def score(rows):
    keys = set()
    matched = []
    robots = set()
    for r in rows:
        key = (r["robot"], r["t_ns"])
        if type(key[1]) != int or not key[0] or key in keys:
            raise ValueError("invalid/duplicate robot timestamp")
        keys.add(key)
        robots.add(key[0])
        gt, est = r["gt_xy"], r["est_xy"]
        for v in (gt,) if est is None else (gt, est):
            if len(v) != 2 or not all(math.isfinite(x) for x in v):
                raise ValueError("invalid coordinates")
        if est is not None:
            matched.append((est,gt,key[0]))
    n = len(matched)
    if not rows:
        raise ValueError("no eligible ground truth")
    result = dict(gt_samples=len(rows), matched_samples=n, sample_coverage=n/len(rows),
                  represented_robots=len({r for _,_,r in matched}), eligible_robots=len(robots),
                  planar_ate_rmse_m=None)
    if n < 2:
        return result
    ex, ey, gx, gy = [sum(v)/n for v in zip(*(e+g for e,g,_ in matched))]
    c = s = 0.0
    for (x,y),(u,v),_ in matched:
        c += (x-ex)*(u-gx)+(y-ey)*(v-gy)
        s += (x-ex)*(v-gy)-(y-ey)*(u-gx)
    norm = math.hypot(c,s)
    if norm < 1e-12:
        return result
    c, s = c/norm, s/norm
    result["planar_ate_rmse_m"] = math.sqrt(sum(
        (c*(x-ex)-s*(y-ey)+gx-u)**2+(s*(x-ex)+c*(y-ey)+gy-v)**2
        for (x,y),(u,v),_ in matched)/n)
    return result


if __name__ == "__main__":
    cli = argparse.ArgumentParser(description=__doc__)
    cli.add_argument("samples", type=Path, help="JSON array with robot,t_ns,gt_xy,est_xy")
    print(json.dumps(score(json.loads(cli.parse_args().samples.read_text())),indent=2))
