#!/usr/bin/env python3
"""vio_input.py: visual-inertial estimator input for one robot, from the shared cleaned inputs (pipeline.inputs).

  python3 -m pipeline.vio_input <robot_dir> <robot> <inputs_dir> <calib_root> <registry.json> <out_dir> [--imu notched|raw]

Writes <out_dir>/:
  vio.mcap / vio.cdrstream + topics.json   /cam0/image_raw (mono8, rectified, recorded upside-down orientation,
                                           stamps from shared pairs_host.txt) and /imu0 (external
                                           IMU, host clock; lidar line notched by default, as Kalibr was calibrated)
  kalibr_imucam_chain.yaml                 rectified K, zero distortion, T_cam_imu + timeshift from the robot's
                                           committed Kalibr candidate (registry)
  kalibr_imu_chain.yaml                    the candidate's residual-matched noise (that noise was fitted on notched IMU)
  vio_input.json                           sources, counts, up axis from the stationary pre-roll, camera-in-IMU
Refuses robots without a committed camera-IMU candidate (registry "kalibr": null).
"""
import argparse
import json
import struct
import sys
from pathlib import Path

import cv2
import numpy as np
import yaml
from mcap.reader import make_reader
from mcap_ros2.writer import Writer

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from pipeline import inputs as shared  # noqa: E402
from pipeline.adapters import robot_bag  # noqa: E402

FORMAT_VERSION = 3   # 3: image stamps carry the registry Kalibr shift (inputs.to_host); yaml shift is the remainder


def schema_text(bag, topic):
    with open(bag, "rb") as f:
        for sch, ch, _ in make_reader(f).iter_messages(topics=[topic]):
            return sch.data.decode()
    raise ValueError(f"no {topic} in {bag}")


def build_imu_chain_config(noise):
    # OpenVINS requires these matrices even when no intrinsic corrections are supplied.
    return {"imu0": {"T_i_b": np.eye(4).tolist(),
                     "accelerometer_noise_density": float(noise["accelerometer_noise_density"]),
                     "accelerometer_random_walk": float(noise["accelerometer_random_walk"]),
                     "gyroscope_noise_density": float(noise["gyroscope_noise_density"]),
                     "gyroscope_random_walk": float(noise["gyroscope_random_walk"]),
                     "model": "calibrated", "rostopic": "/imu0", "time_offset": 0.0,
                     "update_rate": float(noise.get("update_rate", 220.0)),
                     "Tw": np.eye(3).tolist(), "R_IMUtoGYRO": np.eye(3).tolist(),
                     "Ta": np.eye(3).tolist(), "R_IMUtoACC": np.eye(3).tolist(),
                     "Tg": np.zeros((3, 3)).tolist()}}


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    for k in ("robot_dir", "robot", "inputs", "calib_root", "registry", "out"):
        ap.add_argument(k)
    ap.add_argument("--imu", choices=("notched", "raw"), default="notched")
    a = ap.parse_args(argv)
    reg = json.loads(Path(a.registry).read_text())["robots"][a.robot]
    if not reg.get("kalibr"):
        raise SystemExit(f"{a.robot}: no committed camera-IMU calibration in the registry; inertial input refused")
    croot = Path(a.calib_root)
    cand_path = croot / reg["kalibr"]
    cand = yaml.safe_load(cand_path.read_text())
    T_cam_imu = np.asarray(cand["T_cam_imu"]["matrix"], float)
    shift = float(cand["timeshift_cam_imu_s"])
    if cand.get("noise_file"):
        # the candidates write noise_file relative to their own folder (pass2/imu.yaml) or to the robot's ext_imu folder
        # (kalibr_20261127_rerun/imu.yaml: agv100/101/108); the second form crashed OpenVINS on those robots until 9 Dec
        tries = [cand_path.parent / cand["noise_file"], cand_path.parent.parent / cand["noise_file"]]
        noise_path = next((p for p in tries if p.is_file()), tries[0])
    else:
        noise_path = croot / reg["imu_noise"]
    noise = yaml.safe_load(noise_path.read_text())
    out = Path(a.out); out.mkdir(parents=True, exist_ok=True)
    inp = Path(a.inputs)
    shared.build(a.robot_dir, a.robot, inp)
    z = np.load(inp / "imu.npz")
    t_imu, X = z["t_ns"], z[a.imu]
    rgbd = inp / "rgbd"
    fx, fy, cx, cy, w, h = [float(v) for v in (rgbd / "calibration.txt").read_text().split()]
    image_events = []
    for line in (rgbd / "pairs_host.txt").read_text().splitlines():
        if line.strip():
            host_ns, color, _ = line.split()
            image_events.append((shared.parse_stamp_ns(host_ns), int(Path(color).stem)))

    bag = robot_bag(Path(a.robot_dir))
    topics = json.loads((inp / "inputs.json").read_text())["topics"]
    with open(out / "vio.mcap", "wb") as stream:
        wr = Writer(stream)
        s_img = wr.register_msgdef("sensor_msgs/msg/Image", schema_text(bag, topics["/camera/color/image_raw"]))
        s_imu = wr.register_msgdef("sensor_msgs/msg/Imu", schema_text(bag, topics["/imu"]))
        events = [(host_ns, 1, camera_ns) for host_ns, camera_ns in image_events]
        events += [(int(t), 0, i) for i, t in enumerate(t_imu)]
        events.sort()
        for t, kind, ref in events:
            stamp = {"sec": t // 10**9, "nanosec": t % 10**9}
            if kind == 1:
                g = cv2.imread(str(rgbd / "rgb" / f"{ref}.png"), cv2.IMREAD_GRAYSCALE)
                if g is None:
                    raise SystemExit(f"missing image rgb/{ref}.png")
                wr.write_message("/cam0/image_raw", s_img, {"header": {"stamp": stamp, "frame_id": "cam0"},
                                 "height": g.shape[0], "width": g.shape[1], "encoding": "mono8", "is_bigendian": 0,
                                 "step": g.shape[1], "data": g.tobytes()}, log_time=t, publish_time=t)
            else:
                gx, gy, gz, ax, ay, az = (float(v) for v in X[ref])
                wr.write_message("/imu0", s_imu, {"header": {"stamp": stamp, "frame_id": "imu0"},
                                 "orientation": {"x": 0.0, "y": 0.0, "z": 0.0, "w": 1.0},
                                 "orientation_covariance": [-1.0] + [0.0] * 8,
                                 "angular_velocity": {"x": gx, "y": gy, "z": gz}, "angular_velocity_covariance": [0.0] * 9,
                                 "linear_acceleration": {"x": ax, "y": ay, "z": az},
                                 "linear_acceleration_covariance": [0.0] * 9}, log_time=t, publish_time=t)
        wr.finish()
    topics = {"/cam0/image_raw": "sensor_msgs/msg/Image", "/imu0": "sensor_msgs/msg/Imu"}
    tid = {n: i for i, n in enumerate(topics)}
    with open(out / "vio.mcap", "rb") as f, open(out / "vio.cdrstream", "wb") as s:
        for _, ch, m in make_reader(f).iter_messages():
            s.write(struct.pack("<BqI", tid[ch.topic], m.log_time, len(m.data))); s.write(m.data)
    (out / "topics.json").write_text(json.dumps([{"name": n, "type": t} for n, t in topics.items()]))

    imucam = {"cam0": {"T_cam_imu": T_cam_imu.tolist(), "cam_overlaps": [], "camera_model": "pinhole",
                       "distortion_coeffs": [0.0, 0.0, 0.0, 0.0], "distortion_model": "radtan",
                       "intrinsics": [fx, fy, cx, cy], "resolution": [int(w), int(h)],
                       "rostopic": "/cam0/image_raw",
                       # image stamps come from pairs_host.txt, which already carries the registry shift
                       "timeshift_cam_imu": shift - shared.load(inp).get("camera_time_shift_ns", 0) / 1e9}}
    imu = build_imu_chain_config(noise)
    for name, d in (("kalibr_imucam_chain.yaml", imucam), ("kalibr_imu_chain.yaml", imu)):
        (out / name).write_text("%YAML:1.0\n---\n" + yaml.safe_dump(d, default_flow_style=True, sort_keys=False))
    acc = X[:440, 3:6]
    info = {"format_version": FORMAT_VERSION, "robot": a.robot, "images": len(image_events),
            "imu": int(len(t_imu)), "imu_variant": a.imu,
            "camera_clock": shared.load(inp), "kalibr_candidate": str(reg["kalibr"]),
            "noise_file": str(noise_path.relative_to(croot)), "timeshift_cam_imu_s": shift,
            "intrinsics": [fx, fy, cx, cy, w, h], "orientation": "as recorded (camera upside down)",
            "imu_up_axis": (acc.mean(0) / np.linalg.norm(acc.mean(0))).tolist(), "preroll_accel_std": acc.std(0).tolist(),
            "camera_in_imu_m": np.linalg.inv(T_cam_imu)[:3, 3].tolist()}
    (out / "vio_input.json").write_text(json.dumps(info, indent=1) + "\n")
    return info


if __name__ == "__main__":
    print(json.dumps(main(), indent=1))
