"""Wheel + gyro odometry: wheel-encoder displacement with heading from the external IMU's gyro (shared inputs
pipeline.inputs: odom_reint.tum and imu.npz, both on the host clock). No camera, no Kalibr, no initialisation motion.

* Displacement: each step's body-frame displacement is recovered exactly from consecutive odom_reint poses (which
  integrate the /odom twist with the midpoint heading), so the wheels' forward and sideways (mecanum) motion is kept
  and only their yaw is replaced.
* Heading: the yaw rate is the gyro axis along gravity, signed so that yaw is about +z up: the sign of the mean
  accelerometer reading on that axis (+g upright board, -g upside-down board, e.g. agv108), so no registry
  orientation is needed. Lidar-line notched gyro (imu.npz "notched").
* Gyro bias: one constant, the median yaw rate over samples where the wheels report the robot stationary
  (|v| < 1 mm/s and |w| < 0.002 rad/s from the wheel steps, held >= 0.5 s). Robots stand still before and after
  every run, so this needs no extra recording. Falls back to zero (reported) if there is no stationary second.
* Integration: heading is the cumulative trapezoid of the bias-corrected yaw rate, sampled at the odometry stamps;
  each wheel step is rotated by the gyro heading at its midpoint.
"""
import json
import math
from pathlib import Path

import numpy as np

from pipeline import inputs as shared
from pipeline import tum

NAME = "wheel_gyro"
INPUTS = ("odom", "imu")
RUNTIME = "local"


def _read_tum(path):
    t, p = [], []
    for line in Path(path).read_text().split("\n"):
        if line.strip():
            s, *v = line.split(); sec, _, frac = s.partition(".")
            t.append(int(sec) * 10**9 + int((frac + "000000000")[:9]))
            x, y, _, _, _, qz, qw = map(float, v)
            p.append((x, y, 2 * math.atan2(qz, qw)))
    return np.array(t, np.int64), np.array(p)


def body_steps(t, p):
    """Body-frame displacement of each odometry step (inverse of inputs.py's midpoint integration)."""
    dth = np.angle(np.exp(1j * np.diff(p[:, 2])))
    mid = p[:-1, 2] + 0.5 * dth
    dx, dy = np.diff(p[:, 0]), np.diff(p[:, 1])
    c, s = np.cos(mid), np.sin(mid)
    return np.c_[c * dx + s * dy, -s * dx + c * dy], dth, np.diff(t) / 1e9


def integrate(t_odom, p_odom, t_imu, gyro, accel, stationary_hold_s=0.5):
    """-> (rows [(t_ns, x, y, yaw)], report)."""
    axis = int(np.argmax(np.abs(accel.mean(0))))
    sign = float(np.sign(accel[:, axis].mean()))
    wz = sign * gyro[:, axis]
    d, dth, dt = body_steps(t_odom, p_odom)
    with np.errstate(divide="ignore", invalid="ignore"):
        still = (np.hypot(*d.T) / dt < 1e-3) & (np.abs(dth) / dt < 2e-3) & (dt > 0)
    # stationary intervals held for >= stationary_hold_s
    keep = np.zeros(len(t_imu), bool); start = None
    for k in range(len(still) + 1):
        if k < len(still) and still[k]:
            start = k if start is None else start
        elif start is not None:
            a, b = t_odom[start], t_odom[k]
            if (b - a) / 1e9 >= stationary_hold_s:
                keep |= (t_imu >= a) & (t_imu <= b)
            start = None
    bias = float(np.median(wz[keep])) if keep.sum() >= 50 else 0.0
    w = wz - bias
    yaw_imu = np.concatenate([[0.0], np.cumsum(0.5 * (w[1:] + w[:-1]) * np.diff(t_imu) / 1e9)])
    yaw = np.interp(t_odom, t_imu, yaw_imu)
    yaw -= yaw[0]
    mid = 0.5 * (yaw[1:] + yaw[:-1])
    c, s = np.cos(mid), np.sin(mid)
    xy = np.vstack([[0.0, 0.0], np.cumsum(np.c_[c * d[:, 0] - s * d[:, 1], s * d[:, 0] + c * d[:, 1]], 0)])
    rows = [(int(t_odom[k]), xy[k, 0], xy[k, 1], float(yaw[k])) for k in range(len(t_odom))]
    covered = (t_odom >= t_imu[0]) & (t_odom <= t_imu[-1])
    rep = {"gravity_axis": "xyz"[axis], "gravity_sign": sign, "gyro_bias_rad_s": bias,
           "stationary_imu_samples": int(keep.sum()), "bias_from_stationary": bool(keep.sum() >= 50),
           "odom_steps": int(len(d)), "odom_stamps_inside_imu": float(covered.mean())}
    return rows, rep


def run(robot_dir: Path, robot: str, out: Path, cfg: dict):
    inp = Path(out).parents[1] / "inputs" / robot
    if not ((inp / "imu.npz").is_file() and (inp / "odom_reint.tum").is_file()):
        shared.build(robot_dir, robot, inp, cfg.get("preprocessing"))
    t_odom, p_odom = _read_tum(inp / "odom_reint.tum")
    imu = np.load(inp / "imu.npz")
    data = imu["notched"] if "notched" in imu.files else imu["raw"]
    rows, rep = integrate(t_odom, p_odom, imu["t_ns"].astype(np.int64), data[:, :3], imu["raw"][:, 3:6])
    out = Path(out)
    tum.write(out, [(t, x, y, 0.0, 0.0, 0.0, math.sin(th / 2), math.cos(th / 2)) for t, x, y, th in rows],
              {"algorithm": NAME, "robot": robot, "frame": "base", "up_axis": [0, 0, 1], "forward_axis": [1, 0, 0],
               "metric": True, "planar": True,
               "source": "wheel-encoder displacement (odom_reint) with heading from the bias-corrected external gyro"})
    (out / "wheel_gyro.json").write_text(json.dumps(rep, indent=1) + "\n")
    return rep
