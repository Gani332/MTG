"""ORB-SLAM3 RGB-D-inertial (upstream 4452a3c, offline runner runtime/orbslam3_rgbd_inertial_offline.cc), single robot.

RUNTIME "vanilla". Same build as the RGB-D adapter (runtime/orbslam3_build.sh). Inputs: the shared cleaned RGB-D
export (host-clock pairs) and the lidar-notched external IMU; the robot's committed Kalibr extrinsic + time shift and
Kalibr IMU noise model from the registry (robots.json "kalibr", "imu_noise") under the calibration root. A robot
without both is BLOCKED, not run with guessed values. Default ORB-SLAM3 behaviour incl. loop closure and IMU
initialisation (which resets the map until the IMU is initialised; untracked frames lower the coverage).
Output: camera poses of the largest map (final, offline), converted from ORB-SLAM3's IMU-body poses with the run's
own extrinsic (pipeline.orbslam3_vi).
cfg: calib_root (default: the repo's agv2_ws/src/agv_bringup/calibration), registry, orb (ORB_SLAM3 dir, default
$SCR/orbslam3/ORB_SLAM3), sif, binds, perturbation (sensitivity studies only: see pipeline.orbslam3_vi.perturb).
"""
import json
from pathlib import Path

from pipeline import inputs as shared, orbslam3_vi as VI, tum
from pipeline.adapters.openvins import SCR, shared_inputs

NAME = "orbslam3_vi"
INPUTS = ("rgbd", "imu")
RUNTIME = "vanilla"
PUB = Path(__file__).resolve().parents[2]


def run(robot_dir: Path, robot: str, out: Path, cfg: dict):
    out = Path(out); out.mkdir(parents=True, exist_ok=True)
    registry = Path(cfg.get("registry") or PUB / "pipeline" / "robots.json")
    T_ic, shift, noise, sources = VI.load_calibration(robot, cfg, registry)       # SystemExit -> BLOCKED
    if cfg.get("perturbation"):
        T_ic, shift = VI.perturb(T_ic, shift, cfg["perturbation"])
    inp, rgbd = shared_inputs(Path(robot_dir), robot, out, cfg)
    # pairs_host.txt already carries the registry's Kalibr shift (inputs.to_host); apply only the remainder (0 unless
    # a perturbation study changes it), so frames and IMU are aligned once, not twice.
    shift -= shared.load(inp).get("camera_time_shift_ns", 0) / 1e9
    host = shared.host_stamps_by_camera(rgbd)
    frames = []
    for line in (rgbd / "pairs.txt").read_text().splitlines():
        if line.strip():
            _, c, d = line.split(); frames.append((host[int(Path(c).stem)], c, d))
    imu = VI.imu_csv(inp, inp / "imu_notched.csv")
    orb = Path(cfg.get("orb") or SCR / "orbslam3" / "ORB_SLAM3")
    rc, log = VI.run(rgbd, frames, imu, T_ic, shift, noise, out, cfg, orb)
    if rc != 0:
        raise RuntimeError(f"rgbd_inertial_offline exit {rc}: {log[-400:]}")
    rows, repeated = VI.camera_rows(out / "run" / "CameraTrajectoryEuRoC.txt", sorted(h for h, _, _ in frames),
                                    shift, T_ic)
    if len(rows) < 10:
        raise RuntimeError("ORB-SLAM3 RGB-D-inertial produced too few poses")
    # Recorded upside-down colour optical frame: x = robot-left, y = physical up, z = forward.
    tum.write(out, rows, {"algorithm": NAME, "robot": robot, "frame": "camera", "up_axis": [0, 1, 0],
                          "forward_axis": [0, 0, 1], "metric": True, "planar": False,
                          "source": "ORB-SLAM3 RGB-D-inertial SaveTrajectoryEuRoC (largest map, final, offline), "
                                    "camera pose via the run's T_imu_cam; stamps on host clock"})
    info = {"poses": len(rows), "frames": len(frames), "repeated_untracked_dropped": repeated, **VI.log_stats(log),
            "calibration": sources, "perturbation": cfg.get("perturbation")}
    (out / "orbslam3_vi.json").write_text(json.dumps(info, indent=1) + "\n")
    return info
