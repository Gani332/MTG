"""RTAB-Map 0.23.14 RGB-D visual odometry (rtabmap_replay in swarmslam.sif), the S1-proven front end.

RUNTIME "vanilla". Chain (unchanged from runtime/slamcmp/real_job.sh): shared RGB-D export -> private copy ->
rgbd_pairs.py manifest -> mount_flip.py (cameras are upside down; flips the copy in place, never the shared export,
which OpenVINS needs in the calibrated orientation) -> rtabmap_replay -> rgbd_pairs.py restamp (exact ns ids).
cfg: rtab (binary, default $SCR/rtabmap_replay_build/rtabmap_replay), sif (default ~/orkar/sif/swarmslam.sif),
binds (host paths mounted into Singularity; default ["/scratch0"]).
Output: camera pose in RTAB-Map's odometry frame (x forward, z up after the flip; x, y, z, yaw only).
"""
import csv
import math
import os
import shutil
import subprocess
import sys
from pathlib import Path

from pipeline import inputs as shared, tum
from pipeline.adapters.openvins import SCR, shared_inputs

NAME = "rtabmap_vo"
INPUTS = ("rgbd",)
RUNTIME = "vanilla"
PUB = Path(__file__).resolve().parents[2]
SC = PUB / "physical_profile" / "slam_comparison"


def run(robot_dir: Path, robot: str, out: Path, cfg: dict):
    out = Path(out); out.mkdir(parents=True, exist_ok=True)
    inp, rgbd = shared_inputs(Path(robot_dir), robot, out, cfg)
    host_stamps = shared.host_stamps_by_camera(rgbd)
    work = out / "rgbd_flipped"
    if not (work / "mount_flip.json").exists():
        shutil.rmtree(work, ignore_errors=True)
        shutil.copytree(rgbd, work)
        subprocess.run([sys.executable, str(SC / "rgbd_pairs.py"), "manifest", str(work)], check=True)
        subprocess.run([sys.executable, str(SC / "mount_flip.py"), str(work)], check=True)
    rtab = Path(cfg.get("rtab") or SCR / "rtabmap_replay_build" / "rtabmap_replay")
    sif = Path(cfg.get("sif") or Path.home() / "orkar/sif/swarmslam.sif")
    binds = cfg.get("binds", ["/scratch0"])
    if not isinstance(binds, list) or not all(isinstance(path, str) and Path(path).exists() for path in binds):
        raise ValueError("adapter binds must be a list of existing host paths")
    vo = out / "vo"
    if not (vo / "odometry.csv").exists():
        shutil.rmtree(vo, ignore_errors=True)
        cmd = ["singularity", "exec", "--cleanenv"]
        for path in binds:
            cmd.extend(("--bind", path))
        cmd.extend((str(sif), "bash", "-c",
                    f". /opt/ros/humble/setup.bash; OMP_NUM_THREADS=1 {rtab} {work} {vo}"))
        p = subprocess.run(cmd,
                           capture_output=True, text=True)
        (out / "vo.log").write_text(p.stdout + p.stderr)
        if p.returncode != 0:
            raise RuntimeError(f"rtabmap_replay exit {p.returncode}: {(p.stdout + p.stderr)[-400:]}")
    subprocess.run([sys.executable, str(SC / "rgbd_pairs.py"), "restamp", str(work), str(vo / "odometry.csv"),
                    str(vo / "odometry_ids.csv")], check=True)
    rows = []
    with open(vo / "odometry_ids.csv") as f:
        for r in csv.DictReader(f):
            sec, _, frac = r["t_s"].partition(".")
            camera_ns = int(sec) * 10**9 + int((frac + "000000000")[:9])
            try:
                t = host_stamps[camera_ns]
            except KeyError as e:
                raise ValueError(f"RTAB-Map output refers to unknown RGB-D stamp {camera_ns}") from e
            y = float(r["yaw_rad"])
            rows.append((t, float(r["x_m"]), float(r["y_m"]), float(r["z_m"]), 0.0, 0.0, math.sin(y / 2), math.cos(y / 2)))
    tum.write(out, rows, {"algorithm": NAME, "robot": robot, "frame": "camera", "up_axis": [0, 0, 1],
                          "forward_axis": [1, 0, 0], "metric": True, "planar": False,
                          "source": "rtabmap_replay odometry_ids.csv (x, y, z, yaw) after mount flip; stamps on host clock"})
    return {"poses": len(rows)}
