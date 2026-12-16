#!/usr/bin/env python3
"""inputs.py: the shared, cleaned per-robot inputs every adapter reads. Built once per robot, cached.

  python3 -m pipeline.inputs <robot_dir> <robot> <inputs_dir>

<inputs_dir>/
  rgbd/            benchmark_rgbd.py export of the whole bag: rectified colour (factory plumb_bob), depth registered
                   to colour with the RealSense /tf_static factory extrinsics, start-up stagger dropped and counted.
                   PNG names and pairs.txt keep camera-header stamps; pairs_host.txt carries corrected host stamps
  clock.json       camera clock -> host clock: linear fit of the lower envelope of (record - header) of the colour
                   stream in 5 s windows (D455 drifts ~-70..-80 ppm), anchored at the first image, plus the robot's
                   Kalibr camera-IMU time shift (camera_time_shift_ns, from the registry). to_host() applies both
  imu.npz          external IMU on the host clock: t_ns, raw (n x 6: gyro xyz, accel xyz) and notched (lidar line
                   removed with the exact Kalibr detector/filter, pipeline.imu_clean); duplicates/backward stamps dropped
  odom_reint.tum   wheel odometry re-integrated from the /odom twist (the recorded /odom pose doubles yaw)
  inputs.json      every count, fit and band above
Adapters must consume pairs_host.txt for camera time and odom_reint.tum for wheel odometry.
"""
import json
import math
import shutil
import struct
import subprocess
import sys
from pathlib import Path

import numpy as np
from mcap.reader import make_reader
from mcap_ros2.decoder import DecoderFactory
from benchmark_rgbd import ALIGNED, COLOR_INFO, RGB
from benchmark_rgbd import DEPTH_INFO, EXTRINSICS, RAW_DEPTH

PUB = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(PUB))
from pipeline import imu_clean  # noqa: E402
from pipeline.adapters import resolve_topics, robot_bag  # noqa: E402

IMG, IMU, ODOM = "/camera/color/image_raw", "/imu", "/odom"
TF_STATIC = "/tf_static"
# Robot tags as printed (apriltags_tag36h11_100-109.pdf / 110-114.pdf): tag36h11, ID = robot number, the same ID on
# all four faces of the robot's tag cube, black square 7.6 cm. Cube half-width 49.5 mm (tagMount.stl, ~99 x 102 mm).
# Wall (landmark) tags: IDs 0-99, one ID per wall (lab: IDs 0-3, N/E/S/W walls). Black square 7.7 cm (measured 2026-12-02).
DEFAULT_PREPROCESSING = {"apriltag": {"enabled": True, "every_n_frames": 1, "robot_tag_ids": [100, 199],
                                      "tag_size_m": 0.076, "cube_half_width_m": 0.0495,
                                      "landmark_tag_ids": [0, 99], "landmark_tag_size_m": 0.077}}


def header_ns(data):
    sec, nsec = struct.unpack_from("<iI", data, 4)
    return sec * 10**9 + nsec


def clock_fit(rec_ns, hdr_ns):
    t = (rec_ns - rec_ns[0]) / 1e9
    d = (rec_ns - hdr_ns) / 1e6
    win = (t // 5).astype(int)
    xs, ys = [], []
    for w in np.unique(win):
        k = win == w
        if k.sum() > 5:
            i = np.argmin(d[k]); xs.append(t[k][i]); ys.append(d[k][i])
    slope, icpt = np.polyfit(xs, ys, 1)
    return {"slope_ppm": float(slope * 1000), "floor_delay_ms_at_start": float(icpt),
            "fit_sd_ms": float(np.std(np.array(ys) - (slope * np.array(xs) + icpt))), "windows": len(xs),
            "anchor_header_ns": int(hdr_ns[0]),
            "correction_at_end_ms": float(slope * (hdr_ns[-1] - hdr_ns[0]) / 1e9)}


def to_host(ns, clock):
    """Camera header ns -> host-clock ns: removes the linear drift, then adds the robot's Kalibr camera-IMU time shift
    (t_imu = t_cam + shift; the external IMU is stamped on the host clock), so camera poses, tag sightings and the
    MoCap evaluation share one clock. Inputs built before the shift was applied carry none (0)."""
    return int(ns + clock["slope_ppm"] * 1e-6 * (ns - clock["anchor_header_ns"]) + clock.get("camera_time_shift_ns", 0))


def camera_time_shift(robot, registry=None, calib_root=None):
    """The robot's committed Kalibr time shift: {"camera_time_shift_ns", "camera_time_shift_source"}. Assumes, as the
    inertial adapters always have, that the header-to-host offset of the D455 is the same in the calibration clips and
    the run once drift is removed. A robot without a committed candidate gets 0 and source None (reported, not hidden)."""
    import yaml
    registry = Path(registry or PUB / "pipeline" / "robots.json")
    root = Path(calib_root or PUB.parent / "agv2_ws" / "src" / "agv_bringup" / "calibration")
    reg = json.loads(registry.read_text())["robots"].get(robot) or {}
    if not reg.get("kalibr"):
        return {"camera_time_shift_ns": 0, "camera_time_shift_source": None}
    k = yaml.safe_load((root / reg["kalibr"]).read_text())
    shift = k.get("timeshift_cam_imu_s", k.get("cam0", {}).get("timeshift_cam_imu"))
    if shift is None:
        raise ValueError(f"{root / reg['kalibr']}: no timeshift_cam_imu_s / cam0.timeshift_cam_imu")
    return {"camera_time_shift_ns": int(round(float(shift) * 1e9)), "camera_time_shift_source": str(reg["kalibr"])}


def check_calibration(inputs_root, robots=None, registry=None, calib_root=None):
    """Refuse to run on inputs whose applied camera time shift differs from the registry's current Kalibr candidate.
    Every robot under inputs_root (or the named robots) that has a clock.json is checked; all mismatches are listed in
    one SystemExit. Changes nothing: fix the inputs (apply_camera_time_shift / correct_timeshift.py) and rerun.
    Added 12 Dec after 28/206 robot-recordings of the final run were built before their shift was registered."""
    root = Path(inputs_root)
    if not root.is_dir():
        return 0
    names = robots or sorted(p.name for p in root.iterdir() if p.is_dir())
    bad, checked = [], 0
    for r in names:
        if not (root / r / "clock.json").is_file():
            continue
        have = load(root / r)
        want = camera_time_shift(r, registry, calib_root)
        checked += 1
        if int(have.get("camera_time_shift_ns", 0)) != want["camera_time_shift_ns"] or \
                have.get("camera_time_shift_source") != want["camera_time_shift_source"]:
            bad.append(f"  {r}: inputs {have.get('camera_time_shift_ns', 0)} ns ({have.get('camera_time_shift_source')})"
                       f" vs registry {want['camera_time_shift_ns']} ns ({want['camera_time_shift_source']})")
    if bad:
        raise SystemExit(f"REFUSING TO RUN: inputs in {root} do not match the calibration registry "
                         f"(camera time shift):\n" + "\n".join(bad))
    return checked


def apply_camera_time_shift(d, robot):
    """Bring cached inputs to the robot's current Kalibr time shift without re-exporting images: clock.json,
    pairs_host.txt and the tag rows' host_stamp_ns. Returns the clock (unchanged if already current)."""
    d = Path(d)
    clock = load(d)
    shift = camera_time_shift(robot)
    if all(clock.get(k) == v for k, v in shift.items()):
        return clock
    clock.update(shift)
    (d / "clock.json").write_text(json.dumps(clock, indent=1) + "\n")
    write_host_pairs(d / "rgbd", clock)
    tags = d / "apriltags.jsonl"
    if tags.is_file():
        try:
            rows = [json.loads(l) for l in tags.read_text().splitlines() if l.strip()]
            for row in rows:
                row["host_stamp_ns"] = to_host(row["camera_stamp_ns"], clock)
        except (ValueError, KeyError, TypeError):
            rows = None   # unreadable or stale detections: left for build()'s detection refresh to replace
        if rows is not None:
            tags.write_text("".join(json.dumps(r, separators=(",", ":")) + "\n" for r in rows))
    return clock


def parse_stamp_ns(text):
    sec, _, frac = text.partition(".")
    return int(sec) * 10**9 + int((frac + "000000000")[:9])


def preprocessing_config(config=None):
    config = {} if config is None else config
    if not isinstance(config, dict) or set(config) - {"apriltag"}:
        raise ValueError("preprocessing config supports only the 'apriltag' section")
    tag = config.get("apriltag", {})
    keys = set(DEFAULT_PREPROCESSING["apriltag"])
    if not isinstance(tag, dict) or set(tag) - keys:
        raise ValueError(f"apriltag config supports only {sorted(keys)}")
    enabled = tag.get("enabled", DEFAULT_PREPROCESSING["apriltag"]["enabled"])
    every = tag.get("every_n_frames", DEFAULT_PREPROCESSING["apriltag"]["every_n_frames"])
    if not isinstance(enabled, bool):
        raise ValueError("preprocessing.apriltag.enabled must be a boolean")
    if isinstance(every, bool) or not isinstance(every, int) or every < 1:
        raise ValueError("preprocessing.apriltag.every_n_frames must be a positive integer")
    ids = tag.get("robot_tag_ids", DEFAULT_PREPROCESSING["apriltag"]["robot_tag_ids"])
    size = tag.get("tag_size_m", DEFAULT_PREPROCESSING["apriltag"]["tag_size_m"])
    half = tag.get("cube_half_width_m", DEFAULT_PREPROCESSING["apriltag"]["cube_half_width_m"])
    if not (isinstance(ids, list) and len(ids) == 2 and all(isinstance(v, int) for v in ids) and ids[0] <= ids[1]):
        raise ValueError("preprocessing.apriltag.robot_tag_ids must be [low, high] integers")
    if not all(isinstance(v, (int, float)) and not isinstance(v, bool) and v > 0 for v in (size, half)):
        raise ValueError("preprocessing.apriltag.tag_size_m and cube_half_width_m must be positive numbers")
    lids = tag.get("landmark_tag_ids", DEFAULT_PREPROCESSING["apriltag"]["landmark_tag_ids"])
    lsize = tag.get("landmark_tag_size_m", DEFAULT_PREPROCESSING["apriltag"]["landmark_tag_size_m"])
    if not (isinstance(lids, list) and len(lids) == 2 and all(isinstance(v, int) for v in lids) and lids[0] <= lids[1]):
        raise ValueError("preprocessing.apriltag.landmark_tag_ids must be [low, high] integers")
    if not (isinstance(lsize, (int, float)) and not isinstance(lsize, bool) and lsize > 0):
        raise ValueError("preprocessing.apriltag.landmark_tag_size_m must be a positive number")
    if not (lids[1] < ids[0] or ids[1] < lids[0]):
        raise ValueError("robot and landmark tag ID ranges must not overlap")
    return {"apriltag": {"enabled": enabled, "every_n_frames": every, "robot_tag_ids": ids,
                         "tag_size_m": float(size), "cube_half_width_m": float(half),
                         "landmark_tag_ids": lids, "landmark_tag_size_m": float(lsize)}}


def write_host_pairs(rgbd_dir, clock):
    """Write host-clock pair stamps while preserving camera-clock image filenames."""
    rgbd = Path(rgbd_dir)
    lines = []
    for line in (rgbd / "pairs.txt").read_text().splitlines():
        if not line.strip():
            continue
        stamp, color, depth = line.split()
        camera_ns = int(Path(color).stem)
        if parse_stamp_ns(stamp) != camera_ns:
            raise ValueError(f"camera stamp in {stamp} does not match image filename {color}")
        host_ns = to_host(camera_ns, clock)
        lines.append(f"{host_ns // 10**9}.{host_ns % 10**9:09d} {color} {depth}\n")
    (rgbd / "pairs_host.txt").write_text("".join(lines))
    return lines


DEPTH_WARMUP_FRACTION = 0.25   # of the run's median valid-depth fraction
DEPTH_WARMUP_SAMPLES = 60
DEPTH_WARMUP_MAX_PAIRS = 300   # a recording whose depth never comes up is an error, not a warm-up


def trim_depth_warmup(rgbd_dir):
    """Drop leading RGB-D pairs recorded before the depth stream came up: pairs whose valid-depth fraction is below
    DEPTH_WARMUP_FRACTION of the run's median (median over DEPTH_WARMUP_SAMPLES evenly spaced pairs). Only leading
    pairs are dropped, never mid-run ones (low depth mid-run is scene content). Same rule for every robot and method.
    Surveyed 34 recordings (S1, S4, S5): one first frame at 0.02 against a median of 0.48, every other leading frame
    >= 0.30. pairs.txt keeps only the kept pairs; the original list is saved as pairs.untrimmed.txt and the outcome is
    recorded in export.json["depth_warmup"]. Idempotent. Returns that record."""
    import cv2
    rgbd = Path(rgbd_dir)
    meta_path = rgbd / "export.json"
    meta = json.loads(meta_path.read_text())
    if "depth_warmup" in meta:
        return meta["depth_warmup"]
    lines = [l for l in (rgbd / "pairs.txt").read_text().splitlines() if l.strip()]

    def valid(i):
        z = cv2.imread(str(rgbd / lines[i].split()[2]), cv2.IMREAD_UNCHANGED)
        if z is None:
            raise FileNotFoundError(f"missing depth image for pair {i} in {rgbd}")
        return float((z > 0).mean())

    idx = np.unique(np.linspace(0, len(lines) - 1, min(DEPTH_WARMUP_SAMPLES, len(lines))).astype(int))
    median = float(np.median([valid(i) for i in idx]))
    threshold = DEPTH_WARMUP_FRACTION * median
    n = 0
    while n < len(lines) and valid(n) < threshold:
        n += 1
        if n > DEPTH_WARMUP_MAX_PAIRS:
            raise ValueError(f"{rgbd}: depth below {threshold:.3f} valid for the first {n} pairs; not a warm-up")
    record = {"rule": "drop leading pairs with valid-depth fraction < fraction x run median",
              "fraction": DEPTH_WARMUP_FRACTION, "median_valid_fraction": median, "threshold": threshold,
              "dropped_leading_pairs": n,
              "first_kept_camera_ns": int(Path(lines[n].split()[1]).stem) if n < len(lines) else None}
    if n:
        untrimmed = rgbd / "pairs.untrimmed.txt"
        if not untrimmed.exists():
            untrimmed.write_text("\n".join(lines) + "\n")
        (rgbd / "pairs.txt").write_text("\n".join(lines[n:]) + "\n")
        meta["pairs"] = len(lines) - n
    meta["depth_warmup"] = record
    meta_path.write_text(json.dumps(meta, indent=1) + "\n")
    return record


def drop_tags_before(tags_path, first_camera_ns):
    """Remove tag detections from dropped warm-up frames (camera_stamp_ns before the first kept pair)."""
    tags_path = Path(tags_path)
    if first_camera_ns is None or not tags_path.is_file():
        return 0
    rows = [l for l in tags_path.read_text().splitlines() if l.strip()]
    keep = [l for l in rows if json.loads(l).get("camera_stamp_ns", first_camera_ns) >= first_camera_ns]
    if len(keep) != len(rows):
        tags_path.write_text("".join(l + "\n" for l in keep))
    return len(rows) - len(keep)


def host_stamps_by_camera(rgbd_dir):
    """Load the shared camera-header -> corrected host-clock mapping."""
    rgbd = Path(rgbd_dir)
    camera = (rgbd / "pairs.txt").read_text().splitlines()
    host = (rgbd / "pairs_host.txt").read_text().splitlines()
    if len(camera) != len(host):
        raise ValueError(f"camera/host RGB-D pair counts differ in {rgbd}")
    result = {}
    for camera_line, host_line in zip(camera, host):
        if not camera_line.strip() or not host_line.strip():
            raise ValueError(f"empty RGB-D pair in {rgbd}")
        camera_stamp, camera_color, camera_depth = camera_line.split()
        host_stamp, host_color, host_depth = host_line.split()
        camera_ns = int(Path(camera_color).stem)
        if (parse_stamp_ns(camera_stamp) != camera_ns or
                (camera_color, camera_depth) != (host_color, host_depth)):
            raise ValueError(f"camera/host RGB-D pair identity mismatch in {rgbd}")
        result[camera_ns] = parse_stamp_ns(host_stamp)
    if len(result) != len(camera):
        raise ValueError(f"duplicate camera stamps in RGB-D pairs in {rgbd}")
    return result


APRILTAG_FORMAT = 2   # 2: tag range from the registered depth image (tag size only as fallback)
DEPTH_PATCH_FRAC = 0.3   # half-width of the depth patch at the tag centre, as a fraction of the tag's pixel width
DEPTH_MIN_VALID = 0.5    # fraction of valid depth pixels needed in that patch


def depth_range_scale(depth_mm, corners, t_cam):
    """Scale for a tag-size PnP translation so its optical-axis depth matches the registered depth image at the tag
    centre (median of the central patch). Tags are ~10 px wide at 2.5 m, where tag-size range reads 5-11 % long
    (S4 vs MoCap) while depth is within ~2 %. Returns (scale, valid_fraction) or (None, valid_fraction)."""
    c = np.asarray(corners, float).reshape(4, 2); u, v = c.mean(0)
    h = max(2, int(round(DEPTH_PATCH_FRAC * np.ptp(c[:, 0]))))
    H, W = depth_mm.shape[:2]
    patch = depth_mm[max(0, int(round(v)) - h):min(H, int(round(v)) + h + 1),
                     max(0, int(round(u)) - h):min(W, int(round(u)) + h + 1)].astype(float)
    ok = patch[patch > 0]
    frac = float(len(ok)) / max(patch.size, 1)
    if frac < DEPTH_MIN_VALID or t_cam[2] <= 0:
        return None, frac
    return float(np.median(ok)) / 1000.0 / float(t_cam[2]), frac


def detect_apriltags(rgbd_dir, output, config):
    """Detect AprilTag 36h11 in configured sampled shared RGB-D frames; write one JSONL row per sampled frame."""
    settings = preprocessing_config(config)["apriltag"]
    path = Path(output)
    if not settings["enabled"]:
        path.unlink(missing_ok=True)
        return {"enabled": False, "family": "36h11", "every_n_frames": settings["every_n_frames"],
                "frames_sampled": 0, "frames_with_detections": 0, "detections": 0}
    import cv2

    if not hasattr(cv2, "aruco"):
        raise RuntimeError("AprilTag detection is enabled, but OpenCV was built without the aruco module")
    aruco = cv2.aruco
    dictionary = aruco.getPredefinedDictionary(aruco.DICT_APRILTAG_36h11)
    if hasattr(aruco, "ArucoDetector"):
        detector = aruco.ArucoDetector(dictionary, aruco.DetectorParameters())
        detect_markers = detector.detectMarkers
    elif hasattr(aruco, "DetectorParameters_create") and hasattr(aruco, "detectMarkers"):
        parameters = aruco.DetectorParameters_create()
        detect_markers = lambda image: aruco.detectMarkers(image, dictionary, parameters=parameters)
    else:
        raise RuntimeError("AprilTag detection is enabled, but OpenCV lacks a supported aruco detector API")
    host_stamps = host_stamps_by_camera(rgbd_dir)
    every = settings["every_n_frames"]
    fx, fy, cx, cy = [float(v) for v in (Path(rgbd_dir) / "calibration.txt").read_text().split()[:4]]
    K = np.array([[fx, 0, cx], [0, fy, cy], [0, 0, 1]])   # rectified images: zero distortion
    def square_of(size):
        s2 = size / 2
        return np.array([[-s2, s2, 0], [s2, s2, 0], [s2, -s2, 0], [-s2, -s2, 0]], dtype=np.float64)  # aruco order
    lo_id, hi_id = settings["robot_tag_ids"]
    llo, lhi = settings["landmark_tag_ids"]

    def tag_pose(corner, landmark=False, depth=None):
        """Tag pose in the RECORDED (unflipped) colour optical frame. Robot tags also give the observed cube centre;
        landmark (wall) tags give the tag centre and its outward normal only. Orientation and bearing from the tag
        corners (IPPE); range from the registered depth image when it has valid pixels at the tag (range_source)."""
        square = square_of(settings["landmark_tag_size_m"] if landmark else settings["tag_size_m"])
        img = corner.reshape(4, 2).astype(np.float64)
        ok, rvec, tvec = cv2.solvePnP(square, img, K, None, flags=cv2.SOLVEPNP_IPPE_SQUARE)
        if not ok:
            return None
        R, _ = cv2.Rodrigues(rvec)
        t = tvec.ravel()
        proj, _ = cv2.projectPoints(square, rvec, tvec, K, None)
        err = float(np.sqrt(((proj.reshape(4, 2) - img) ** 2).sum(1).mean()))
        # Outward face normal = the axis that points back towards the camera (true for any visible tag); this does
        # not depend on the solver's z convention (with aruco corner order, IPPE_SQUARE's +z points INTO the face).
        normal = R[:, 2] if R[:, 2] @ t < 0 else -R[:, 2]
        t_size = t.copy(); source = "tag_size"; frac = None
        if depth is not None:
            k, frac = depth_range_scale(depth, img, t)
            if k is not None:
                t = t * k; source = "depth"
        out = {"t_cam_m": t.round(5).tolist(), "normal_cam": normal.round(5).tolist(), "reproj_px": round(err, 3),
               "range_m": round(float(np.linalg.norm(t)), 4), "range_source": source,
               "range_tag_size_m": round(float(np.linalg.norm(t_size)), 4),
               "depth_valid_frac": None if frac is None else round(frac, 2)}
        if landmark:
            out["landmark"] = True
        else:
            centre = t - settings["cube_half_width_m"] * normal   # cube centre: half a cube behind the face
            out["cube_centre_cam_m"] = centre.round(5).tolist()
        return out
    frames_sampled = frames_with_detections = detections = 0
    with path.open("w") as stream:
        for frame_index, line in enumerate((Path(rgbd_dir) / "pairs.txt").read_text().splitlines()):
            if frame_index % every:
                continue
            _, color, depth_name = line.split()
            camera_ns = int(Path(color).stem)
            image = cv2.imread(str(Path(rgbd_dir) / color), cv2.IMREAD_COLOR)
            if image is None:
                raise OSError(f"could not read shared RGB-D colour frame: {Path(rgbd_dir) / color}")
            gray = cv2.cvtColor(image, cv2.COLOR_BGR2GRAY)
            corners, ids, _ = detect_markers(gray)
            depth = None
            if ids is not None and (Path(rgbd_dir) / depth_name).is_file():
                depth = cv2.imread(str(Path(rgbd_dir) / depth_name), cv2.IMREAD_UNCHANGED)
            found = [] if ids is None else [
                {"id": int(tag_id), "corners_px": corner.reshape(4, 2).tolist(),
                 **({"pose": tag_pose(corner, depth=depth)} if lo_id <= int(tag_id) <= hi_id else
                    {"pose": tag_pose(corner, landmark=True, depth=depth)} if llo <= int(tag_id) <= lhi else {})}
                for tag_id, corner in zip(ids.flatten(), corners)
            ]
            frames_sampled += 1
            frames_with_detections += bool(found)
            detections += len(found)
            row = {"frame_index": frame_index, "camera_stamp_ns": camera_ns,
                   "host_stamp_ns": host_stamps[camera_ns], "detections": found}
            stream.write(json.dumps(row, separators=(",", ":")) + "\n")
    return {"enabled": True, "format": APRILTAG_FORMAT, "range": "registered depth at tag centre (tag size fallback)",
            "family": "36h11", "every_n_frames": every, "robot_tag_ids": [lo_id, hi_id],
            "landmark_tag_ids": [llo, lhi], "landmark_tag_size_m": settings["landmark_tag_size_m"],
            "tag_size_m": settings["tag_size_m"], "cube_half_width_m": settings["cube_half_width_m"],
            "pose_frame": "recorded colour optical frame (camera upside down), rectified K",
            "frames_sampled": frames_sampled, "frames_with_detections": frames_with_detections,
            "detections": detections}


def load(inputs_dir):
    d = Path(inputs_dir)
    return json.loads((d / "clock.json").read_text())


def prepare_imu(imu_rows):
    """Return unique-timestamp IMU samples with all gyro and accel axes."""
    data = np.asarray(imu_rows, dtype=float)
    if data.ndim != 2 or data.shape[1] != 7:
        raise ValueError(f"expected IMU rows with timestamp and six axes, got shape {data.shape}")
    t_ns = data[:, 0].astype(np.int64)
    samples = data[:, 1:]
    keep = np.concatenate([[True], np.diff(t_ns) > 0])
    samples, t_ns = samples[keep], t_ns[keep]
    fs = 1e9 / np.median(np.diff(t_ns))
    notched, lines = imu_clean.notch(t_ns / 1e9, samples, fs)
    return t_ns, samples, notched, fs, lines, int((~keep).sum())


def build(robot_dir, robot, inputs_dir, preprocessing=None):
    d = Path(inputs_dir); d.mkdir(parents=True, exist_ok=True)
    requested_preprocessing = preprocessing_config(preprocessing) if preprocessing is not None else None
    bag = robot_bag(Path(robot_dir))
    stat = bag.stat()
    source = {"path": str(bag.resolve()), "size_bytes": stat.st_size, "mtime_ns": stat.st_mtime_ns}
    if (d / "inputs.json").exists():
        info = json.loads((d / "inputs.json").read_text())
        if info.get("source") != source:
            raise RuntimeError(f"cached inputs in {d} were built from a different MCAP")
        cached_preprocessing = preprocessing_config(info.get("preprocessing"))
        preprocessing = requested_preprocessing or cached_preprocessing
        if (d / "rgbd" / "pairs.txt").is_file() and (d / "rgbd" / "export.json").is_file():
            had = "depth_warmup" in json.loads((d / "rgbd" / "export.json").read_text())
            warm = trim_depth_warmup(d / "rgbd")
            if not had:
                if warm["dropped_leading_pairs"] and (d / "clock.json").is_file():
                    write_host_pairs(d / "rgbd", load(d))
                    drop_tags_before(d / "apriltags.jsonl", warm["first_kept_camera_ns"])
                info["rgbd"] = json.loads((d / "rgbd" / "export.json").read_text())
                (d / "inputs.json").write_text(json.dumps(info, indent=1) + "\n")
        if (not (d / "rgbd" / "pairs_host.txt").is_file() and
                (d / "rgbd" / "pairs.txt").is_file() and (d / "clock.json").is_file()):
            write_host_pairs(d / "rgbd", load(d))
        if (d / "rgbd" / "pairs.txt").is_file() and (d / "clock.json").is_file():
            clock = apply_camera_time_shift(d, robot)
            if info.get("camera_clock") != clock:
                info["camera_clock"] = clock
                (d / "inputs.json").write_text(json.dumps(info, indent=1) + "\n")
        required_outputs = (d / "topic_map.json", d / "clock.json", d / "imu.npz",
                            d / "odom_reint.tum", d / "rgbd" / "calibration.txt",
                            d / "rgbd" / "export.json", d / "rgbd" / "pairs.txt",
                            d / "rgbd" / "pairs_host.txt")
        missing = [str(path) for path in required_outputs if not path.is_file()]
        if missing:
            raise RuntimeError(f"incomplete cached inputs in {d}; missing {missing}")
        changed = requested_preprocessing is not None and requested_preprocessing != cached_preprocessing
        absent = preprocessing["apriltag"]["enabled"] and (
            not (d / "apriltags.jsonl").is_file() or info.get("apriltags", {}).get("format") != APRILTAG_FORMAT)
        if changed or absent:   # settings changed, or detections removed to force a fresh pass
            info["apriltags"] = detect_apriltags(d / "rgbd", d / "apriltags.jsonl", preprocessing)
            info["preprocessing"] = preprocessing
            (d / "inputs.json").write_text(json.dumps(info, indent=1) + "\n")
        return info
    preprocessing = requested_preprocessing or preprocessing_config()
    topic_map = resolve_topics(
        bag, (IMG, IMU, ODOM, RGB, COLOR_INFO, ALIGNED, RAW_DEPTH, DEPTH_INFO, EXTRINSICS, TF_STATIC),
        required=(IMG, IMU, ODOM, RGB, COLOR_INFO),
    )
    if ALIGNED not in topic_map and not (
        RAW_DEPTH in topic_map and DEPTH_INFO in topic_map and
        (EXTRINSICS in topic_map or TF_STATIC in topic_map)
    ):
        raise ValueError(f"{bag}: no supported aligned or registerable depth stream")
    (d / "topic_map.json").write_text(json.dumps(topic_map, indent=1) + "\n")
    if not (d / "rgbd" / "calibration.txt").exists():
        rgbd = d / "rgbd"
        if rgbd.is_symlink():
            raise ValueError(f"refusing to rebuild RGB-D output through symlink: {rgbd}")
        if rgbd.exists():
            shutil.rmtree(rgbd)
        subprocess.run([sys.executable, str(PUB / "benchmark_rgbd.py"), str(bag), str(d / "rgbd"),
                        "--extrinsics-from-tf", "--topic-map", str(d / "topic_map.json")],
                       check=True, stdout=subprocess.DEVNULL)
    trim_depth_warmup(d / "rgbd")
    rec, hdr, imu, odom = [], [], [], []
    dec = DecoderFactory()
    with open(bag, "rb") as f:
        for sch, ch, m in make_reader(f).iter_messages(topics=[topic_map[IMG], topic_map[IMU], topic_map[ODOM]]):
            if ch.topic == topic_map[IMG]:
                rec.append(m.log_time); hdr.append(header_ns(m.data))
                continue
            msg = dec.decoder_for(ch.message_encoding, sch)(m.data)
            t = msg.header.stamp.sec * 10**9 + msg.header.stamp.nanosec
            if ch.topic == topic_map[IMU]:
                w, a = msg.angular_velocity, msg.linear_acceleration
                imu.append((t, w.x, w.y, w.z, a.x, a.y, a.z))
            else:
                v = msg.twist.twist
                odom.append((t, v.linear.x, v.linear.y, v.angular.z))
    clock = {**clock_fit(np.asarray(rec, np.int64), np.asarray(hdr, np.int64)), **camera_time_shift(robot)}
    (d / "clock.json").write_text(json.dumps(clock, indent=1) + "\n")
    write_host_pairs(d / "rgbd", clock)

    t_ns, raw_imu, notched, fs, lines, dropped_imu = prepare_imu(imu)
    np.savez_compressed(d / "imu.npz", t_ns=t_ns, raw=raw_imu, notched=notched)

    rows, last, x, y, th = [], None, 0.0, 0.0, 0.0
    for t, vx, vy, wz in odom:
        if last is not None:
            dt = (t - last) / 1e9
            if dt <= 0:
                continue
            dt = 0.0 if dt > 0.5 else dt
            mid = th + 0.5 * wz * dt
            x += (vx * math.cos(mid) - vy * math.sin(mid)) * dt
            y += (vx * math.sin(mid) + vy * math.cos(mid)) * dt
            th += wz * dt
        last = t
        rows.append(f"{t // 10**9}.{t % 10**9:09d} {x:.9f} {y:.9f} 0.0 0.0 0.0 {math.sin(th / 2):.9f} {math.cos(th / 2):.9f}")
    (d / "odom_reint.tum").write_text("\n".join(rows) + "\n")

    tag_info = detect_apriltags(d / "rgbd", d / "apriltags.jsonl", preprocessing)
    info = {"robot": robot, "bag": bag.name, "source": source, "topics": topic_map, "camera_clock": clock,
            "preprocessing": preprocessing, "apriltags": tag_info,
            "imu": {"samples": int(len(t_ns)), "dropped_nonincreasing": dropped_imu, "rate_hz": float(fs),
                    "notch": lines},
            "odom": {"poses": len(rows), "note": "re-integrated from /odom twist; recorded pose yaw is doubled"},
            "rgbd": json.loads((d / "rgbd" / "export.json").read_text())}
    (d / "inputs.json").write_text(json.dumps(info, indent=1) + "\n")
    return info


if __name__ == "__main__":
    print(json.dumps(build(*sys.argv[1:4]), indent=1))
