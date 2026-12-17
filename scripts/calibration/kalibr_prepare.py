#!/usr/bin/env python3
"""kalibr_prepare.py: turn a kalibr_record.sh clip (ROS 2 MCAP) into a ROS 1 bag for Kalibr, with the lidar
vibration line notched out of /imu.

Run on a workstation, never on the Pi. Kalibr only reads ROS 1 bags; nothing on the robots changes.

What it does, per clip:
  1. Reads /imu and the colour image with their original header stamps.
  2. Finds the lidar line in THIS clip (it drifts 17.5-17.8 Hz between nights): the IMU is high-passed at 8 Hz
     for detection only, so hand motion (mostly < 5 Hz) cannot be mistaken for the line, then the same
     detect_lines() as imu_allan.py picks the fundamental and its (aliased) harmonics.
  3. Applies the zero-phase notch bank (sosfiltfilt) to the raw /imu, per continuous segment. Zero phase means
     no delay is added, so Kalibr's timeshift_cam_imu is not biased by the filter.
  4. Writes <out>/<clip>.bag: /imu (filtered) and the image as mono8 (Kalibr converts to grey anyway; 1/3 size),
     bag time = header stamp.
  5. Writes <out>/<clip>_imu_psd.png (before/after spectra) and <out>/<clip>_prepare.json (bands, counts).

Usage:
  python3 scripts/calibration/kalibr_prepare.py <clip_dir> --factory [--out DIR]
      (recommended) undistort with the clip's factory camera_info and write <clip>_factory.bag plus
      <clip>_factory-camchain.yaml (zero-distortion pinhole, factory K) for Kalibr
  python3 scripts/calibration/kalibr_prepare.py <clip_dir> --factory-k fx,fy,cx,cy --factory-d=k1,k2,p1,p2,k3
      same, for clips without camera_info (take the values from a session bag of the same camera)
  python3 scripts/calibration/kalibr_prepare.py <clip_dir> [--no-notch]
      raw images, for Kalibr to estimate intrinsics itself (not repeatable run to run; comparison only)
"""
from __future__ import annotations

import argparse
import json
import sys
from pathlib import Path

import numpy as np
from scipy import signal

sys.path.insert(0, str(Path(__file__).resolve().parent))
from imu_allan import apply_bank, chunk_spectra, detect_lines, notch_bank  # noqa: E402

IMU = "/imu"
IMAGE = "/camera/color/image_raw"
CAMERA_INFO = "/camera/color/camera_info"


def read_clip(bag: Path):
    from rosbags.highlevel import AnyReader
    from rosbags.typesys import Stores, get_typestore

    imu_t, imu_x, imu_frame, images, info = [], [], "imu_link", [], None
    with AnyReader([bag], default_typestore=get_typestore(Stores.ROS2_HUMBLE)) as r:
        conns = [c for c in r.connections if c.topic in (IMU, IMAGE, CAMERA_INFO)]
        found = {c.topic for c in conns}
        if not {IMU, IMAGE} <= found:
            sys.exit(f"{bag}: need {IMU} and {IMAGE}, found {sorted(c.topic for c in r.connections)}")
        for c, _, raw in r.messages(connections=conns):
            m = r.deserialize(raw, c.msgtype)
            st = (int(m.header.stamp.sec), int(m.header.stamp.nanosec))
            if c.topic == CAMERA_INFO:
                if info is None:
                    info = {"k": [float(m.k[0]), float(m.k[4]), float(m.k[2]), float(m.k[5])],
                            "d": [float(v) for v in m.d], "model": m.distortion_model,
                            "size": (int(m.width), int(m.height))}
                continue
            if c.topic == IMU:
                imu_t.append(st[0] + st[1] * 1e-9)
                w, a = m.angular_velocity, m.linear_acceleration
                imu_x.append((w.x, w.y, w.z, a.x, a.y, a.z))
                imu_frame = m.header.frame_id
            else:
                images.append((st, m))
    return np.array(imu_t), np.array(imu_x), imu_frame, images, info


def to_mono8(m):
    enc = m.encoding.lower()
    buf = np.frombuffer(bytes(m.data), np.uint8)
    if enc == "mono8":
        return buf.reshape(m.height, m.step)[:, :m.width].copy()
    if enc in ("rgb8", "bgr8"):
        im = buf.reshape(m.height, m.step)[:, :m.width * 3].reshape(m.height, m.width, 3).astype(np.float32)
        r, g, b = (im[..., 0], im[..., 1], im[..., 2]) if enc == "rgb8" else (im[..., 2], im[..., 1], im[..., 0])
        return np.clip(np.rint(0.299 * r + 0.587 * g + 0.114 * b), 0, 255).astype(np.uint8)
    sys.exit(f"unsupported image encoding {m.encoding}")


def undistorter(K4, D5, width, height):
    """Factory plumb_bob (k1 k2 p1 p2 k3) -> distortion-free pinhole with the SAME K, as a remap function.
    Kalibr's radtan model has no k3, so the factory model cannot be handed to Kalibr directly; undistorting
    first and declaring a zero-distortion pinhole with the factory K estimates the transform against exactly
    the intrinsics the dataset ships."""
    import cv2
    fx, fy, cx, cy = K4
    K = np.array([[fx, 0, cx], [0, fy, cy], [0, 0, 1]], dtype=np.float64)
    m1, m2 = cv2.initUndistortRectifyMap(K, np.array(D5, dtype=np.float64), None, K, (width, height), cv2.CV_32FC1)
    return lambda img: cv2.remap(img, m1, m2, cv2.INTER_LINEAR, borderMode=cv2.BORDER_CONSTANT, borderValue=0)


def segments(t, fs):
    """index ranges of continuous IMU data (split at gaps > 5 periods)"""
    cut = np.where(np.diff(t) > 5 / fs)[0] + 1
    edges = np.concatenate([[0], cut, [len(t)]])
    return list(zip(edges[:-1], edges[1:]))


def notch(t, x, fs, args):
    hp = signal.butter(4, 8.0, btype="highpass", fs=fs, output="sos")
    xd = signal.sosfiltfilt(hp, x, axis=0)
    f, P = chunk_spectra(xd, fs)
    # Hand motion leaves strong power below ~10 Hz even after the high-pass, and detect_lines() would then take
    # the 17.5 Hz line for the 3rd harmonic of ~5.8 Hz and notch real motion (seen on the 23 Nov clips). The
    # lidar line has always been 17.2-17.8 Hz, so flatten everything below --min-line-hz to the floor level.
    lo = f < args.min_line_hz
    P = P.copy()
    P[:, :, lo] = np.median(P[:, :, ~lo & (f < 0.95 * fs / 2)], axis=2, keepdims=True)
    lines = detect_lines(f, P, fs, args.min_line_ratio, args.harmonic_ratio, args.max_harmonic)
    if lines["detected"] and min(b["lo_hz"] for b in lines["bands"]) < args.min_line_hz:
        sys.exit(f"refusing: a notch band starts below {args.min_line_hz} Hz and would remove hand motion: "
                 f"{lines['bands']}")
    if args.no_notch or not lines["detected"]:
        return x.copy(), lines, f
    bank = notch_bank(lines["bands"], fs)
    y = np.empty_like(x)
    for a, b in segments(t, fs):
        if b - a < 200:            # too short for a stable zero-phase filter; leave untouched
            y[a:b] = x[a:b]
        else:
            y[a:b] = apply_bank(x[a:b], bank)
    return y, lines, f


def psd_plot(path, x, y, fs, lines, title):
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt

    names = ["gyro x", "gyro y", "gyro z", "accel x", "accel y", "accel z"]
    fig, axs = plt.subplots(2, 3, figsize=(15, 7), sharex=True)
    nper = min(4096, len(x))
    for i, ax in enumerate(axs.flat):
        f, p0 = signal.welch(x[:, i] - x[:, i].mean(), fs=fs, nperseg=nper)
        _, p1 = signal.welch(y[:, i] - y[:, i].mean(), fs=fs, nperseg=nper)
        ax.semilogy(f, p0, lw=0.7, label="raw")
        ax.semilogy(f, p1, lw=0.7, label="notched")
        for bnd in lines.get("bands", []):
            ax.axvspan(bnd["lo_hz"], bnd["hi_hz"], color="r", alpha=0.12)
        ax.set_title(names[i]); ax.grid(alpha=0.3)
    axs[0, 0].legend()
    for ax in axs[1]:
        ax.set_xlabel("Hz")
    fig.suptitle(title)
    fig.tight_layout(); fig.savefig(path, dpi=110); plt.close(fig)


def write_ros1(path: Path, t, y, imu_frame, images, remap=None):
    from rosbags.rosbag1 import Writer
    from rosbags.typesys import Stores, get_typestore

    ts = get_typestore(Stores.ROS1_NOETIC)
    T = ts.types
    Time, Header = T["builtin_interfaces/msg/Time"], T["std_msgs/msg/Header"]
    Imu, Image = T["sensor_msgs/msg/Imu"], T["sensor_msgs/msg/Image"]
    Vec3, Quat = T["geometry_msgs/msg/Vector3"], T["geometry_msgs/msg/Quaternion"]
    no_cov, unknown = np.zeros(9), np.zeros(9)
    unknown[0] = -1.0  # orientation not provided (REP-145)

    events = []
    for i in range(len(t)):
        events.append((int(round(t[i] * 1e9)), 0, i))
    for j, (st, _) in enumerate(images):
        events.append((st[0] * 1_000_000_000 + st[1], 1, j))
    events.sort()

    if path.exists():
        path.unlink()
    with Writer(path) as w:
        ci = w.add_connection(IMU, Imu.__msgtype__, typestore=ts)
        cc = w.add_connection(IMAGE, Image.__msgtype__, typestore=ts)
        seq = [0, 0]
        for ns, kind, k in events:
            stamp = Time(sec=ns // 1_000_000_000, nanosec=ns % 1_000_000_000)
            if kind == 0:
                g, a = y[k, :3], y[k, 3:]
                msg = Imu(header=Header(seq=seq[0], stamp=stamp, frame_id=imu_frame),
                          orientation=Quat(x=0.0, y=0.0, z=0.0, w=1.0), orientation_covariance=unknown,
                          angular_velocity=Vec3(x=float(g[0]), y=float(g[1]), z=float(g[2])),
                          angular_velocity_covariance=no_cov,
                          linear_acceleration=Vec3(x=float(a[0]), y=float(a[1]), z=float(a[2])),
                          linear_acceleration_covariance=no_cov)
                w.write(ci, ns, ts.serialize_ros1(msg, Imu.__msgtype__))
            else:
                st, m = images[k]
                mono = to_mono8(m)
                if remap is not None:
                    mono = remap(mono)
                msg = Image(header=Header(seq=seq[1], stamp=stamp, frame_id=m.header.frame_id),
                            height=mono.shape[0], width=mono.shape[1], encoding="mono8", is_bigendian=0,
                            step=mono.shape[1], data=mono.reshape(-1))
                w.write(cc, ns, ts.serialize_ros1(msg, Image.__msgtype__))
            seq[kind] += 1


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("clip", type=Path, help="kalibr_record.sh bag directory (ROS 2 MCAP)")
    ap.add_argument("--out", type=Path, help="output directory (default: next to the clip)")
    ap.add_argument("--no-notch", action="store_true", help="write the IMU unfiltered (for comparison runs)")
    ap.add_argument("--factory", action="store_true", help="hold the camera at its factory intrinsics, read from the clip's /camera/color/camera_info (recommended; see calibration/ext_imu/kalibr.md)")
    ap.add_argument("--factory-k", help="fx,fy,cx,cy from the robot's /camera/color/camera_info: undistort the images "
                    "with --factory-d and write a zero-distortion pinhole camchain with this K for Kalibr")
    ap.add_argument("--factory-d", help="k1,k2,p1,p2,k3 (plumb_bob) from the same camera_info")
    ap.add_argument("--min-line-hz", type=float, default=10.0,
                    help="ignore lines below this (hand motion lives there; the lidar line is ~17.5 Hz)")
    ap.add_argument("--min-line-ratio", type=float, default=100.0)
    ap.add_argument("--harmonic-ratio", type=float, default=10.0)
    ap.add_argument("--max-harmonic", type=int, default=8)
    args = ap.parse_args(argv)

    clip = args.clip.resolve()
    out = (args.out or clip.parent).resolve()
    out.mkdir(parents=True, exist_ok=True)
    if bool(args.factory_k) != bool(args.factory_d):
        sys.exit("--factory-k and --factory-d go together")
    name = clip.name + ("_raw" if args.no_notch else "") + ("_factory" if (args.factory or args.factory_k) else "")

    t, x, frame, images, info = read_clip(clip)
    remap = None
    if args.factory and not args.factory_k:
        if info is None:
            sys.exit(f"--factory: {CAMERA_INFO} is not in this clip (recorded before kalibr_record.sh saved it); "
                     "pass --factory-k/--factory-d from a session bag of the same camera instead")
        if info["model"] != "plumb_bob" or len(info["d"]) != 5:
            sys.exit(f"--factory: expected plumb_bob with 5 coefficients, got {info['model']} {info['d']}")
        args.factory_k = ",".join(repr(v) for v in info["k"])
        args.factory_d = ",".join(repr(v) for v in info["d"])
        print(f"factory intrinsics from the clip's {CAMERA_INFO}")
    if args.factory_k:
        K4 = [float(v) for v in args.factory_k.split(",")]
        D5 = [float(v) for v in args.factory_d.split(",")]
        if len(K4) != 4 or len(D5) != 5:
            sys.exit("--factory-k needs 4 values, --factory-d needs 5")
        w, h = int(images[0][1].width), int(images[0][1].height)
        remap = undistorter(K4, D5, w, h)
        cam = {"cam0": {"camera_model": "pinhole", "intrinsics": K4, "distortion_model": "radtan",
                        "distortion_coeffs": [0.0, 0.0, 0.0, 0.0], "resolution": [w, h], "rostopic": IMAGE,
                        "cam_overlaps": []}}
        import yaml
        (out / f"{name}-camchain.yaml").write_text(
            "# factory intrinsics, images undistorted with plumb_bob " + args.factory_d + " by kalibr_prepare.py\n"
            + yaml.safe_dump(cam, sort_keys=False, default_flow_style=None))
        print(f"undistorting with factory K {K4} D {D5}; camchain {out / (name + '-camchain.yaml')}")
    d = np.diff(t)
    fs = 1.0 / np.median(d)
    print(f"{clip.name}: /imu {len(t)} samples at {fs:.1f} Hz, {len(images)} images, "
          f"max IMU step {d.max() * 1e3:.1f} ms, backwards {int((d <= 0).sum())}")
    y, lines, _ = notch(t, x, fs, args)
    if lines["detected"]:
        print(f"line fundamental {lines['fundamental_hz_min']:.2f}-{lines['fundamental_hz_max']:.2f} Hz, "
              f"{len(lines['bands'])} bands: " + ", ".join(f"{b['lo_hz']:.1f}-{b['hi_hz']:.1f}" for b in lines["bands"]))
    else:
        print("no vibration line detected; IMU written unfiltered")
    removed = np.sqrt(np.mean((x - y) ** 2, axis=0))
    print("RMS removed gyro x/y/z [rad/s] " + " ".join(f"{v:.4f}" for v in removed[:3]) +
          "  accel x/y/z [m/s^2] " + " ".join(f"{v:.4f}" for v in removed[3:]))

    psd_plot(out / f"{name}_imu_psd.png", x, y, fs, lines, f"{clip.name}: /imu raw vs notched")
    bag = out / f"{name}.bag"
    write_ros1(bag, t, y, frame, images, remap)
    report = {"clip": str(clip), "bag": str(bag), "imu_samples": int(len(t)), "imu_rate_hz": float(fs),
              "imu_frame": frame, "images": len(images), "max_imu_step_ms": float(d.max() * 1e3),
              "notch": not args.no_notch and lines["detected"], "lines": lines,
              "rms_removed": {"gyro_rad_s": removed[:3].tolist(), "accel_m_s2": removed[3:].tolist()}}
    (out / f"{name}_prepare.json").write_text(json.dumps(report, indent=2))
    print(f"wrote {bag} ({bag.stat().st_size / 1e6:.0f} MB)")
    return 0


if __name__ == "__main__":
    sys.exit(main())
