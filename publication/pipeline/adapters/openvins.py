"""OpenVINS (ov_msckf v2.7, ROS 2) monocular-inertial: rectified colour + external IMU, Kalibr calibration.

RUNTIME "container": needs Singularity, swarmslam.sif (ROS 2 Humble) and a built OpenVINS workspace. cfg keys:
  calib_root  main-branch calibration     (required)
  registry    pipeline/robots.json                               (default)
  sif         path to swarmslam.sif   (default $MTG_SIF, else $SCR/sif/swarmslam.sif)
  ov_ws       OpenVINS colcon workspace (default $SCR/openvins_ws)
  binds       host paths mounted into Singularity (default $MTG_BINDS, else [$SCR])
  rate        bag playback rate (default 1.0)
  overrides   {estimator_config key: value} applied to the euroc_mav template
Shared inputs are cached in <out_root>/inputs/<robot>/{rgbd,vio}. Output: IMU pose in OpenVINS's gravity-aligned
world. OpenVINS saves q_GtoI in JPL order; numerically that is the Hamilton quaternion of R_ItoG, i.e. the IMU
orientation in the world, which is what TUM expects (the evaluator's total-yaw ratio exposes a convention error).
"""
import json
import os
import re
import shutil
import subprocess
from pathlib import Path

import numpy as np

from pipeline import tum, vio_input

NAME = "openvins"
INPUTS = ("rgbd", "imu")
RUNTIME = "container"
PUB = Path(__file__).resolve().parents[2]
# Where the container builds and scratch outputs live, the container image, and the host paths mounted into it.
# Override with the SCR, MTG_SIF and MTG_BINDS (colon-separated) environment variables or the per-run cfg keys.
SCR = Path(os.environ.get("SCR", Path.home() / "mtg-slam-work"))
SIF = Path(os.environ.get("MTG_SIF", SCR / "sif" / "swarmslam.sif"))
BINDS = [b for b in os.environ.get("MTG_BINDS", str(SCR)).split(":") if b]

DEFAULTS = {"use_stereo": "false", "max_cameras": "1", "calib_cam_extrinsics": "false",
            "calib_cam_intrinsics": "false", "calib_cam_timeoffset": "false",
            "save_total_state": "true", "init_dyn_use": "true"}


def shared_inputs(robot_dir, robot, out, cfg):
    """Shared, cleaned per-robot inputs (pipeline.inputs), cached in <out_root>/inputs/<robot> for the standard
    job layout <out_root>/<algorithm>/<robot>; cfg["inputs_root"] overrides <out_root>/inputs (experiments)."""
    from pipeline import inputs as shared
    inp = (Path(cfg["inputs_root"]) if cfg.get("inputs_root") else Path(out).parents[1] / "inputs") / robot
    shared.build(robot_dir, robot, inp, cfg.get("preprocessing"))
    return inp, inp / "rgbd"


def patch_config(template, dst, values):
    text = re.sub(
        r"^(\s*[A-Za-z_]\w*:\s*)(true|false)(?=\s*(?:#|$))",
        lambda m: f"{m.group(1)}{int(m.group(2).lower() == 'true')}",
        template.read_text(), flags=re.M | re.I,
    )
    for k, v in values.items():
        pattern = rf"^({re.escape(k)}:\s*)[^\n#]*(\s+#.*)?$"
        if isinstance(v, str) and v.lower() in ("true", "false"):
            v = str(int(v.lower() == "true"))
        text, n = re.subn(
            pattern, lambda m: f"{m.group(1)}{v}{m.group(2) or ''}", text, flags=re.M
        )
        if n != 1:
            raise ValueError(f"estimator_config key {k} not found exactly once")
    dst.write_text(text)


def run(robot_dir: Path, robot: str, out: Path, cfg: dict):
    out = Path(out); out.mkdir(parents=True, exist_ok=True)
    registry = Path(cfg.get("registry") or PUB / "pipeline" / "robots.json")
    inp, rgbd = shared_inputs(Path(robot_dir), robot, out, cfg)
    vio = inp / "vio"
    manifest = vio / "vio_input.json"
    if not manifest.exists() or json.loads(manifest.read_text()).get("format_version") != vio_input.FORMAT_VERSION:
        vio_input.main([str(robot_dir), robot, str(inp), str(cfg["calib_root"]), str(registry), str(vio),
                        "--imu", cfg.get("imu", "notched")])
    info = json.loads(manifest.read_text())
    ov_ws = Path(cfg.get("ov_ws") or SCR / "openvins_ws")
    sif = Path(cfg.get("sif") or SIF)
    conf = out / "config"; conf.mkdir(exist_ok=True)
    for f in ("kalibr_imucam_chain.yaml", "kalibr_imu_chain.yaml"):
        shutil.copy(vio / f, conf / f)
    values = {**DEFAULTS, "filepath_est": f'"{out / "ov_estimate.txt"}"',
              "filepath_std": f'"{out / "ov_estimate_std.txt"}"', **{k: str(v) for k, v in cfg.get("overrides", {}).items()}}
    patch_config(ov_ws / "src/open_vins/config/euroc_mav/estimator_config.yaml", conf / "estimator_config.yaml", values)
    (out / "ov_estimate.txt").unlink(missing_ok=True)
    binds = cfg.get("binds", BINDS)
    if not isinstance(binds, list) or not all(isinstance(path, str) and Path(path).exists() for path in binds):
        raise ValueError("adapter binds must be a list of existing host paths")
    cmd = ["singularity", "exec", "--cleanenv"]
    for path in binds:
        cmd.extend(("--bind", path))
    cmd.extend(("--env", f"OV_WS={ov_ws}", str(sif), "bash",
                str(PUB / "pipeline/runtime/openvins_run.sh"), str(vio), str(out), str(cfg.get("rate", 1.0))))
    p = subprocess.run(cmd, capture_output=True, text=True)
    (out / "run.log").write_text(p.stdout + p.stderr)
    if p.returncode != 0:
        raise RuntimeError(f"openvins_run.sh exit {p.returncode}: {(p.stdout + p.stderr)[-600:]}")

    rows, last = [], None
    for line in (out / "ov_estimate.txt").read_text().split("\n"):
        if not line.strip() or line.startswith("#"):
            continue
        v = line.split()
        t = int(round(float(v[0]) * 1e9))
        if last is not None and t <= last:
            continue
        last = t
        qx, qy, qz, qw, px, py, pz = map(float, v[1:8])
        rows.append((t, px, py, pz, qx, qy, qz, qw))
    up = np.asarray(info["imu_up_axis"], float); up /= np.linalg.norm(up)
    cam = np.asarray(info["camera_in_imu_m"], float)
    fwd = cam - (cam @ up) * up; fwd /= np.linalg.norm(fwd)
    tum.write(out, rows, {"algorithm": NAME, "robot": robot, "frame": "imu", "up_axis": up.round(9).tolist(),
                          "forward_axis": fwd.round(9).tolist(),
                          "metric": True, "planar": False,
                          "source": "OpenVINS save_total_state IMU pose; up = stationary accel, forward = towards camera"})
    return {"poses": len(rows), "vio_input": {k: info[k] for k in ("images", "imu", "camera_clock", "kalibr_candidate")}}
