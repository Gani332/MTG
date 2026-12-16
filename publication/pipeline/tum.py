"""Common estimator output: TUM trajectory + metadata.

Every adapter writes <out>/trajectory.tum and <out>/trajectory.json.

trajectory.tum   one pose per line: "t x y z qx qy qz qw", t in seconds with 9 decimals (exact integer ns),
                 pose of the estimated sensor frame in the estimator's own world frame.
trajectory.json  {"algorithm", "robot", "frame": "base"|"camera"|"imu",
                  "up_axis": [ux, uy, uz]   body-up direction expressed in the sensor frame (decides plane side),
                  "forward_axis": [fx, fy, fz]  robot-forward direction expressed in the sensor frame (gives yaw),
                  "metric": true|false      false for scale-free estimators (Sim alignment reported as headline),
                  "planar": true|false      true if z/roll/pitch are already zero in a floor-aligned frame}
"""
import json
from pathlib import Path

import numpy as np

FRAMES = ("base", "camera", "imu")


def write(out, rows, meta):
    """rows: iterable of (t_ns:int, x, y, z, qx, qy, qz, qw)."""
    out = Path(out)
    out.mkdir(parents=True, exist_ok=True)
    last = None
    with open(out / "trajectory.tum", "w") as f:
        for r in rows:
            t = int(r[0])
            if last is not None and t <= last:
                raise ValueError("trajectory timestamps must strictly increase")
            last = t
            f.write(f"{t // 10**9}.{t % 10**9:09d} " + " ".join(f"{float(v):.9f}" for v in r[1:8]) + "\n")
    check_meta(meta)
    (out / "trajectory.json").write_text(json.dumps(meta, indent=1) + "\n")


def check_meta(meta):
    for k in ("algorithm", "robot", "frame", "up_axis", "forward_axis", "metric", "planar"):
        if k not in meta:
            raise ValueError(f"trajectory.json missing {k}")
    if meta["frame"] not in FRAMES:
        raise ValueError(f"frame must be one of {FRAMES}")
    for k in ("up_axis", "forward_axis"):
        v = np.asarray(meta[k], float)
        if v.shape != (3,) or not np.isclose(np.linalg.norm(v), 1, atol=1e-6):
            raise ValueError(f"{k} must be a unit 3-vector")
    if abs(np.dot(meta["up_axis"], meta["forward_axis"])) > 1e-6:
        raise ValueError("up_axis and forward_axis must be perpendicular")


def read(out):
    out = Path(out)
    meta = json.loads((out / "trajectory.json").read_text())
    check_meta(meta)
    t, P, Q = [], [], []
    for line in (out / "trajectory.tum").read_text().split("\n"):
        if not line.strip() or line.startswith("#"):
            continue
        s, *v = line.split()
        sec, _, frac = s.partition(".")
        t.append(int(sec) * 10**9 + int((frac + "000000000")[:9]))
        v = [float(x) for x in v]
        P.append(v[:3]); Q.append(v[3:7])
    t = np.asarray(t, dtype=np.int64)
    if len(t) < 2 or np.any(np.diff(t) <= 0):
        raise ValueError("trajectory needs >= 2 strictly increasing stamps")
    P, Q = np.asarray(P), np.asarray(Q)
    if not (np.isfinite(P).all() and np.isfinite(Q).all()):
        raise ValueError("non-finite pose in trajectory")
    Q = Q / np.linalg.norm(Q, axis=1, keepdims=True)
    return t, P, Q, meta


def quat_to_R(Q):
    x, y, z, w = Q.T
    return np.stack([
        np.stack([1-2*(y*y+z*z), 2*(x*y-z*w), 2*(x*z+y*w)], -1),
        np.stack([2*(x*y+z*w), 1-2*(x*x+z*z), 2*(y*z-x*w)], -1),
        np.stack([2*(x*z-y*w), 2*(y*z+x*w), 1-2*(x*x+y*y)], -1)], -2)


def yaw_to_quat(yaw):
    return np.stack([np.zeros_like(yaw), np.zeros_like(yaw), np.sin(yaw/2), np.cos(yaw/2)], -1)
