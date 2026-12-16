#!/usr/bin/env python3
"""Combine per-clip Kalibr camera-IMU solves into one candidate file (the schema of the committed candidates,
e.g. ext_imu/agv110/kalibr_20261130/candidate_clip1_clip2.yaml), read by pipeline.orbslam3_vi / openvins.

    python3 scripts/calibration/kalibr_candidate.py OUT.yaml --robot agvNNN --noise imu.yaml \
        --source "..." CAMCHAIN_IMUCAM.yaml [CAMCHAIN_IMUCAM.yaml ...]

Mean of the clip fits: rotation = chordal mean (SVD projection of the summed rotation matrices), translation and
timeshift = arithmetic means. Agreement = the largest pairwise rotation angle, translation distance and timeshift
difference between clips. Status is always candidate_only_not_applied; registering it is a separate decision.
"""
import argparse
import itertools
import math
import re
from pathlib import Path

import numpy as np
import yaml


def load(p):
    k = yaml.safe_load(Path(p).read_text())["cam0"]
    return np.array(k["T_cam_imu"], float), float(k["timeshift_cam_imu"])


def rot_deg(Ra, Rb):
    return math.degrees(math.acos(max(-1.0, min(1.0, (np.trace(Ra.T @ Rb) - 1) / 2))))


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("out"); ap.add_argument("clips", nargs="+")
    ap.add_argument("--robot", required=True); ap.add_argument("--noise", required=True)
    ap.add_argument("--source", required=True); ap.add_argument("--date", required=True)
    a = ap.parse_args()
    fits = [load(c) for c in a.clips]
    T_ic = [np.linalg.inv(T) for T, _ in fits]                     # camera pose in imu_link, per clip
    U, _, Vt = np.linalg.svd(sum(T[:3, :3] for T in T_ic))
    R = U @ np.diag([1, 1, np.linalg.det(U @ Vt)]) @ Vt
    t = np.mean([T[:3, 3] for T in T_ic], axis=0)
    shift = float(np.mean([s for _, s in fits]))
    Tic = np.eye(4); Tic[:3, :3] = R; Tic[:3, 3] = t
    Tci = np.linalg.inv(Tic)
    pairs = list(itertools.combinations(range(len(fits)), 2))
    agree = {"rotation_deg": round(float(max((rot_deg(T_ic[i][:3, :3], T_ic[j][:3, :3]) for i, j in pairs), default=0)), 5),
             "translation_mm": round(float(max((1e3 * np.linalg.norm(T_ic[i][:3, 3] - T_ic[j][:3, 3]) for i, j in pairs),
                                               default=0)), 3),
             "timeshift_ms": round(float(max((1e3 * abs(fits[i][1] - fits[j][1]) for i, j in pairs), default=0)), 5)}
    q = R_to_quat(R)
    clips = [re.sub(r"^camchain-imucam-|-camchain-imucam\.yaml$|\.yaml$", "", Path(c).name) for c in a.clips]
    doc = {"robot": a.robot, "status": "candidate_only_not_applied", "date_utc": a.date,
           "method": f"Kalibr factory-intrinsics camera-IMU calibration, residual-matched noise, {len(clips)} hand-held "
                     "clips solved independently; mean of the clip fits (rotation: chordal mean)",
           "source": a.source, "clips": clips, "noise_file": a.noise,
           "frames": {"camera": "camera_color_optical_frame", "imu": "imu_link"},
           "T_cam_imu": {"meaning": "maps a point in imu_link to camera_color_optical_frame",
                         "matrix": [[round(float(x), 9) for x in r] for r in Tci]},
           "T_imu_cam": {"meaning": "pose of camera_color_optical_frame in imu_link",
                         "matrix": [[round(float(x), 9) for x in r] for r in Tic],
                         "translation_mm": [round(float(x) * 1e3, 3) for x in t],
                         "quaternion_xyzw": [round(float(x), 9) for x in q]},
           "timeshift_cam_imu_s": round(shift, 9),
           "timeshift_convention": "t_imu = t_cam + timeshift_cam_imu",
           "clip_agreement": agree,
           "per_clip": {c: {"camera_in_imu_mm": [round(float(x) * 1e3, 2) for x in T[:3, 3]],
                            "timeshift_ms": round(s * 1e3, 3)} for c, T, (_, s) in zip(clips, T_ic, fits)}}
    Path(a.out).write_text(yaml.safe_dump(doc, sort_keys=False, width=120))
    print(f"{a.robot}: camera in imu_link {doc['T_imu_cam']['translation_mm']} mm, {shift * 1e3:.2f} ms; "
          f"agreement {agree}")


def R_to_quat(R):
    w = math.sqrt(max(0.0, 1 + R[0, 0] + R[1, 1] + R[2, 2])) / 2
    x = math.copysign(math.sqrt(max(0.0, 1 + R[0, 0] - R[1, 1] - R[2, 2])) / 2, R[2, 1] - R[1, 2])
    y = math.copysign(math.sqrt(max(0.0, 1 - R[0, 0] + R[1, 1] - R[2, 2])) / 2, R[0, 2] - R[2, 0])
    z = math.copysign(math.sqrt(max(0.0, 1 - R[0, 0] - R[1, 1] + R[2, 2])) / 2, R[1, 0] - R[0, 1])
    return [x, y, z, w]


if __name__ == "__main__":
    main()
