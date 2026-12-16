"""orbslam3_vi.py: shared ORB-SLAM3 RGB-D-inertial machinery (adapter pipeline.adapters.orbslam3_vi and the
extrinsic sensitivity experiment use the same code path).

* calibration: camera pose in the IMU frame (Kalibr T_imu_cam), time shift (t_imu = t_cam + shift) and the Kalibr IMU
  noise model, located through the registry (robots.json: "kalibr", "imu_noise") under the calibration root.
* perturbation (optional, for sensitivity studies): one-parameter offsets applied to that calibration.
* run: the offline runner (runtime/orbslam3_rgbd_inertial_offline.cc, built by runtime/orbslam3_build.sh) on the
  shared cleaned inputs: host-clock RGB-D pairs (camera clock drift removed, anchored at the first frame, the same
  convention as the Kalibr time shift) and the lidar-notched IMU.
* output: ORB-SLAM3 saves IMU-body poses for inertial sensors; they are converted to the CAMERA pose with the same
  (possibly perturbed) extrinsic the run used, so a perturbation cannot change a score through the reporting frame.
"""
import json
import math
import shutil
import subprocess
import sys
from pathlib import Path

import numpy as np
import yaml

PUB = Path(__file__).resolve().parents[1]
REPO_CALIB = PUB.parent / "agv2_ws" / "src" / "agv_bringup" / "calibration"
sys.path.insert(0, str(PUB / "sim_bench"))
from orb_input import prepare  # noqa: E402

AXES = {"x": 0, "y": 1, "z": 2}


def orthonormal(T):
    """Nearest proper rotation (SVD) for a 4x4 transform read from a file with rounded entries."""
    U, _, Vt = np.linalg.svd(T[:3, :3])
    T = T.copy(); T[:3, :3] = U @ np.diag([1, 1, np.sign(np.linalg.det(U @ Vt))]) @ Vt
    return T


def calib_root(cfg):
    root = Path(cfg.get("calib_root") or REPO_CALIB)
    if not root.is_dir():
        raise SystemExit(f"calibration root not found: {root} (set adapter_cfg.<adapter>.calib_root)")
    return root


def load_calibration(robot, cfg, registry):
    """-> (T_ic 4x4 camera pose in IMU frame, timeshift_cam_imu_s, noise dict, sources). SystemExit if missing."""
    reg = json.loads(Path(registry).read_text())["robots"].get(robot)
    if not reg or not reg.get("kalibr") or not reg.get("imu_noise"):
        raise SystemExit(f"{robot}: no committed Kalibr extrinsic and IMU noise model in the registry")
    root = calib_root(cfg)
    kf, nf = root / reg["kalibr"], root / reg["imu_noise"]
    k = yaml.safe_load(kf.read_text())
    if "T_imu_cam" in k and "matrix" in k["T_imu_cam"]:
        T = np.array(k["T_imu_cam"]["matrix"], float)
    elif "cam0" in k and "T_cam_imu" in k["cam0"]:
        T = np.linalg.inv(np.array(k["cam0"]["T_cam_imu"], float))
    else:
        raise SystemExit(f"{kf}: no T_imu_cam / cam0.T_cam_imu")
    T = orthonormal(T)
    shift = float(k.get("timeshift_cam_imu_s", k.get("cam0", {}).get("timeshift_cam_imu", 0.0)))
    noise = yaml.safe_load(nf.read_text())
    for key in ("gyroscope_noise_density", "accelerometer_noise_density", "gyroscope_random_walk",
                "accelerometer_random_walk", "update_rate"):
        if key not in noise:
            raise SystemExit(f"{nf}: missing {key} (expects a Kalibr imu.yaml)")
    return T, shift, noise, {"kalibr": str(reg["kalibr"]), "imu_noise": str(reg["imu_noise"])}


def axis_rot(ax, a):
    c, s = math.cos(a), math.sin(a)
    return {"x": np.array([[1, 0, 0], [0, c, -s], [0, s, c]]), "y": np.array([[c, 0, s], [0, 1, 0], [-s, 0, c]]),
            "z": np.array([[c, -s, 0], [s, c, 0], [0, 0, 1]])}[ax]


def perturb(T_ic, shift, p):
    """p: {"translation_m": [axis, d]} | {"rotation_rad": [axis, a]} | {"time_s": d} (any combination), about the
    IMU axes (x lateral, y forward, z up on the fleet's mounting)."""
    T = T_ic.copy(); s = shift
    if p.get("translation_m"):
        ax, d = p["translation_m"]; T[AXES[ax], 3] += d
    if p.get("rotation_rad"):
        ax, a = p["rotation_rad"]; T[:3, :3] = axis_rot(ax, a) @ T[:3, :3]
    if p.get("time_s"):
        s += p["time_s"]
    return T, s


def quat_to_R(q):
    x, y, z, w = q
    return np.array([[1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
                     [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
                     [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)]])


def R_to_quat(R):
    w = math.sqrt(max(0.0, 1 + R[0, 0] + R[1, 1] + R[2, 2])) / 2
    x = math.copysign(math.sqrt(max(0.0, 1 + R[0, 0] - R[1, 1] - R[2, 2])) / 2, R[2, 1] - R[1, 2])
    y = math.copysign(math.sqrt(max(0.0, 1 - R[0, 0] + R[1, 1] - R[2, 2])) / 2, R[0, 2] - R[2, 0])
    z = math.copysign(math.sqrt(max(0.0, 1 - R[0, 0] - R[1, 1] + R[2, 2])) / 2, R[1, 0] - R[0, 1])
    return x, y, z, w


def settings_yaml(rgbd, work, T_ic, noise):
    base = work / "orb_input"
    shutil.rmtree(base, ignore_errors=True)
    prepare(rgbd, base)
    m = ", ".join(f"{v:.9f}" for v in T_ic.ravel())
    return (base / "settings.yaml").read_text().rstrip() + f"""
IMU.T_b_c1: !!opencv-matrix
  rows: 4
  cols: 4
  dt: f
  data: [{m}]
IMU.InsertKFsWhenLost: 0
IMU.NoiseGyro: {noise['gyroscope_noise_density']}
IMU.NoiseAcc: {noise['accelerometer_noise_density']}
IMU.GyroWalk: {noise['gyroscope_random_walk']}
IMU.AccWalk: {noise['accelerometer_random_walk']}
IMU.Frequency: {noise['update_rate']}
"""


def imu_csv(inp, dst):
    """Lidar-notched IMU (as used for Kalibr and the noise model) as the runner's CSV, cached."""
    if not dst.is_file():
        d = np.load(inp / "imu.npz")
        np.savetxt(dst, np.column_stack([d["t_ns"] / 1e9, d["notched"]]), delimiter=",", fmt="%.9f")
    return dst


def run(rgbd, frames, imu, T_ic, shift, noise, work, cfg, orb_dir):
    """frames: [(host_ns, rgb_rel, depth_rel)]. Writes work/run/CameraTrajectoryEuRoC.txt; returns (returncode, log)."""
    work = Path(work); run_dir = work / "run"
    traj = run_dir / "CameraTrajectoryEuRoC.txt"
    if traj.is_file():
        return 0, (work / "orb.log").read_text() if (work / "orb.log").exists() else ""
    shutil.rmtree(run_dir, ignore_errors=True); run_dir.mkdir(parents=True)
    (work / "settings.yaml").write_text(settings_yaml(rgbd, work, T_ic, noise))
    with open(work / "assoc.txt", "w") as f:                      # frame times on the IMU clock
        for host_ns, rgb, dep in frames:
            t = host_ns / 1e9 + shift
            f.write(f"{t:.9f} {rgb} {t:.9f} {dep}\n")
    orb = Path(orb_dir)
    exe = orb / "Examples" / "RGB-D-Inertial" / "rgbd_inertial_offline"
    if not exe.is_file():
        raise SystemExit(f"ORB-SLAM3 RGB-D-inertial runner not built at {exe} (pipeline/runtime/orbslam3_build.sh)")
    cmd = ["singularity", "exec", "--cleanenv"]
    for b in cfg.get("binds", ["/scratch0"]):
        cmd += ["--bind", b]
    cmd += [str(cfg.get("sif") or Path.home() / "orkar/sif/swarmslam.sif"), "bash", "-c",
            f"cd {run_dir} && OMP_NUM_THREADS=2 LD_LIBRARY_PATH={orb}/lib:{orb}/Thirdparty/DBoW2/lib:"
            f"{orb}/Thirdparty/g2o/lib:{orb.parent}/install/lib:$LD_LIBRARY_PATH {exe} {orb}/Vocabulary/ORBvoc.txt "
            f"{work / 'settings.yaml'} {rgbd} {work / 'assoc.txt'} {imu}"]
    p = subprocess.run(cmd, capture_output=True, text=True)
    log = p.stdout + p.stderr
    (work / "orb.log").write_text(log)
    return (p.returncode if traj.is_file() else (p.returncode or 1)), log


def camera_rows(traj, host_ns_sorted, shift, T_ic):
    """EuRoC IMU-body poses -> camera poses on the host clock: (rows, repeated_untracked_dropped)."""
    host = np.asarray(host_ns_sorted, np.int64)
    rows, last, repeated = [], None, 0
    for line in Path(traj).read_text().splitlines():
        v = line.split()
        if len(v) < 8:
            continue
        t = round(float(v[0]) - shift * 1e9)
        i = int(np.clip(np.searchsorted(host, t), 1, len(host) - 1))
        h = int(host[i] if abs(host[i] - t) < abs(host[i - 1] - t) else host[i - 1])
        if abs(h - t) > 1_000_000:
            continue
        if last is not None and h <= last:       # upstream re-appends the previous frame for untracked frames
            repeated += 1; continue
        Twb = np.eye(4); Twb[:3, :3] = quat_to_R([float(x) for x in v[4:8]]); Twb[:3, 3] = [float(x) for x in v[1:4]]
        Twc = Twb @ T_ic
        rows.append((h, *Twc[:3, 3], *R_to_quat(Twc[:3, :3]))); last = h
    return rows, repeated


def log_stats(log):
    return {"maps": log.count("Creation of new map with id"), "resets": log.count("Reseting active map"),
            "imu_initialised": "end VIBA 2" in log}
