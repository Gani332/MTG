"""SLAM Toolbox 2D mapping from recorded scans and corrected wheel odometry.

Runs in the shared ROS 2 Humble Singularity image. The recorded /tf_static is not
used: the laser transform is rebuilt from the CAD registry and scan/odometry
hand-eye calibration, while odom->base is rebuilt from odom_reint.tum. Lidar heading (pipeline.lidar_cal): the
MoCap-referenced calibration of the run's own MoCap session (agv2_ws/src/agv_bringup/calibration/lidar/sessions.json),
with the leave-this-run-out value when the run contributed to it; else this run's own scan/odometry fit if it passes
the gate; else another session's value, flagged CROSS-SESSION. The run's own fit is always recorded next to the value
used (cfg lidar_calibration_dir overrides the directory; null disables the MoCap calibrations).
Scored output: the final pose graph saved after playback (every kept scan's loop-closed pose), carried to all scan
times along the wheel odometry; the online map->odom estimate is kept in online/ for reference.
"""
import json
import math
import struct
import subprocess
from pathlib import Path
from types import SimpleNamespace

import numpy as np
from mcap.reader import make_reader
from mcap_ros2.writer import Writer

from pipeline import inputs as shared, lidar, lidar_cal, tum
from pipeline.adapters import robot_bag

NAME = "slam_toolbox"
INPUTS = ("scan", "odom")
RUNTIME = "vanilla"
PUB = Path(__file__).resolve().parents[2]
RUNTIME_DIR = PUB / "pipeline" / "runtime"
LIDAR_CAL_DIR = lidar_cal.CAL_DIR


# Domains 20..99: ROS 2 maps domain d to UDP ports 7400 + 250 d and up, and on Linux only domains 0..101 and 215..232
# stay below the ephemeral port range (32768..60999). The old block 200..232 sat inside it: on 8 Dec domain 206 stopped
# discovering anything on vanilla for 2+ hours (S3B agv106 hung twice) while 50/225 worked, then recovered by itself.
# Safe domains are shared out: SLAM Toolbox 20..67 (four 12-robot blocks), Swarm-SLAM 68..100 (runtime/swarm_run.sh),
# OpenVINS 215..232 (runtime/openvins_run.sh); 0..19 stay free for ad-hoc use.
ROS_DOMAIN_ID_BASE = 20
ROS_DOMAIN_ID_MAX = 67
# SLAM Toolbox stamps every map->odom transform it publishes at (scan time + transform_timeout) so that TF lookups
# can run ahead; measured on S1 agv100: 100 % of captured stamps are exactly 0.2 s after a scan stamp. The capture is
# shifted back by this amount before composing with odometry, else each correction is applied 0.2 s late.
TRANSFORM_TIMEOUT_S = 0.2
# Scans wait in the TF message filter until odometry TF covers their stamp (odom ~14 Hz, scans ~17 Hz). A queue of 1
# dropped ~2 % of scans all through S1 agv100 (203 / 9535, ~22 per minute); keep several.
SCAN_QUEUE_SIZE = 10


def _ros_domain_id(robot, registry, base=ROS_DOMAIN_ID_BASE):
    """base (cfg "ros_domain_id_base") lets two scenarios run on one host at once: give the second run a base past
    the first run's block, e.g. 40 with 12 registered robots. Every id stays in 20..67."""
    robot_names = sorted(registry.get("robots", {}))
    if robot not in robot_names:
        raise ValueError(f"{robot}: robot is not present in the registry")
    if not isinstance(base, int) or base < ROS_DOMAIN_ID_BASE:
        raise ValueError(f"ros_domain_id_base must be an integer >= {ROS_DOMAIN_ID_BASE}, got {base!r}")
    if base + len(robot_names) - 1 > ROS_DOMAIN_ID_MAX:
        raise ValueError(
            f"{robot}: SLAM Toolbox supports at most "
            f"{ROS_DOMAIN_ID_MAX - base + 1} registered robots with domain base {base}"
        )
    return base + robot_names.index(robot)


def _read_odom(path):
    stamps, poses = [], []
    for line in Path(path).read_text().splitlines():
        if not line.strip():
            continue
        stamp, x, y, _z, _qx, _qy, qz, qw = line.split()
        yaw = 2.0 * math.atan2(float(qz), float(qw))
        stamps.append(shared.parse_stamp_ns(stamp))
        poses.append((float(x), float(y), yaw))
    odom_t = np.asarray(stamps, dtype=np.int64)
    odom_pose = np.asarray(poses, dtype=float)
    if odom_pose.ndim != 2 or odom_pose.shape[1] != 3 or len(odom_pose) < 2:
        raise ValueError(f"{path}: expected at least two valid odometry poses")
    if np.any(np.diff(odom_t) <= 0):
        raise ValueError(f"{path}: odometry timestamps must strictly increase")
    odom_pose[:, 2] = np.unwrap(odom_pose[:, 2])
    return odom_t, odom_pose


MSGDEF_DIR = RUNTIME_DIR / "msgdefs"   # ROS 2 Humble definitions as recorded in the fleet's MCAPs (identical across bags)


def _schema_for_type(bag, type_name):
    if bag is None:                      # cached-inputs mode: no bag on this machine
        return (MSGDEF_DIR / (type_name.replace("/", "__") + ".msg")).read_text()
    with Path(bag).open("rb") as stream:
        for schema, channel, _message in make_reader(stream).iter_messages():
            if channel.schema_id is not None and schema.name == type_name:
                return schema.data.decode()
    raise ValueError(f"{bag}: no MCAP schema for {type_name}")


def _stamp(t_ns):
    t_ns = int(t_ns)
    return {"sec": t_ns // 10**9, "nanosec": t_ns % 10**9}


def _tf(transform, parent, child, t_ns):
    x, y, yaw = transform
    return {"transforms": [{
        "header": {"stamp": _stamp(t_ns), "frame_id": parent},
        "child_frame_id": child,
        "transform": {
            "translation": {"x": float(x), "y": float(y), "z": 0.0},
            "rotation": {"x": 0.0, "y": 0.0, "z": math.sin(yaw / 2), "w": math.cos(yaw / 2)},
        },
    }]}


def _build_input(bag, scans, odom_t, odom_pose, calibration, out, min_range, max_range):
    out = Path(out)
    out.mkdir(parents=True, exist_ok=True)
    scan_schema = _schema_for_type(bag, "sensor_msgs/msg/LaserScan")
    tf_schema = _schema_for_type(bag, "tf2_msgs/msg/TFMessage")
    topic_ids = {"/scan": 0, "/tf": 1}
    angle_increment = float(scans["angle_increment"])
    if angle_increment <= 0:
        raise ValueError("SLAM Toolbox input requires scans with a positive angle_increment")
    scan_t = np.asarray(scans["t_ns"], dtype=np.int64)
    if len(scan_t) < 2 or np.any(np.diff(scan_t) <= 0):
        raise ValueError("SLAM Toolbox input requires at least two scans with increasing timestamps")
    scan_time = float(np.median(np.diff(scan_t)) / 1e9)
    if not math.isfinite(scan_time) or scan_time <= 0:
        raise ValueError("SLAM Toolbox scan period must be positive and finite")
    scan_angles = scans["angle_min"] + angle_increment * (scans["ranges"].shape[1] - 1)
    mirrored = bool(calibration["mirror"])
    angle_min = -float(scan_angles) if mirrored else float(scans["angle_min"])

    events = [(int(t), 0, "odom", i) for i, t in enumerate(odom_t)]
    events.extend((int(t), 1, "scan", i) for i, t in enumerate(scan_t))
    events.sort()

    mcap_path = out / "input.mcap"
    with mcap_path.open("wb") as stream:
        writer = Writer(stream)
        scan_id = writer.register_msgdef("sensor_msgs/msg/LaserScan", scan_schema)
        tf_id = writer.register_msgdef("tf2_msgs/msg/TFMessage", tf_schema)
        for t_ns, _priority, kind, i in events:
            if kind == "odom":
                writer.write_message("/tf", tf_id, _tf(odom_pose[i], "odom", "base_footprint", t_ns),
                                     log_time=t_ns, publish_time=t_ns)
            else:
                ranges = scans["ranges"][i].astype(np.float32, copy=True)
                ranges[(ranges < min_range) | (ranges > max_range)] = np.nan
                if mirrored:
                    ranges = ranges[::-1].copy()
                angle_end = angle_min + angle_increment * (len(ranges) - 1)
                msg = {
                    "header": {"stamp": _stamp(t_ns), "frame_id": "laser"},
                    "angle_min": angle_min, "angle_max": angle_end,
                    "angle_increment": angle_increment, "time_increment": 0.0,
                    "scan_time": scan_time,
                    "range_min": float(scans["range_min"]), "range_max": float(scans["range_max"]),
                    "ranges": ranges.tolist(), "intensities": [],
                }
                writer.write_message("/scan", scan_id, msg, log_time=t_ns, publish_time=t_ns)
        writer.finish()

    with mcap_path.open("rb") as stream, (out / "messages.cdrstream").open("wb") as cdr:
        for _schema, channel, message in make_reader(stream).iter_messages():
            payload = message.data
            cdr.write(struct.pack("<BqI", topic_ids[channel.topic], message.log_time, len(payload)))
            cdr.write(payload)
    (out / "topics.json").write_text(json.dumps([
        {"name": "/scan", "type": "sensor_msgs/msg/LaserScan"},
        {"name": "/tf", "type": "tf2_msgs/msg/TFMessage"},
    ]) + "\n")
    return len(events)


def _write_params(path, min_range, max_range, overrides=None):
    """overrides (cfg slam_params): {name: value} replacing or adding SLAM Toolbox ros__parameters."""
    _write_base_params(path, min_range, max_range)
    if overrides:
        lines = path.read_text().splitlines()
        for key, value in overrides.items():
            v = str(value).lower() if isinstance(value, bool) else value
            hit = [i for i, l in enumerate(lines) if l.strip().startswith(f"{key}:")]
            if hit:
                lines[hit[0]] = f"    {key}: {v}"
            else:
                lines.append(f"    {key}: {v}")
        path.write_text("\n".join(lines) + "\n")


def _write_base_params(path, min_range, max_range):
    path.write_text(f"""slam_toolbox:
  ros__parameters:
    use_sim_time: true
    odom_frame: odom
    map_frame: map
    base_frame: base_footprint
    scan_topic: /scan
    mode: mapping
    enable_interactive_mode: false
    transform_publish_period: 0.02
    map_update_interval: 2.0
    resolution: 0.05
    min_laser_range: {min_range}
    max_laser_range: {max_range}
    minimum_time_interval: 0.2
    transform_timeout: {TRANSFORM_TIMEOUT_S}
    scan_queue_size: {SCAN_QUEUE_SIZE}
    tf_buffer_duration: 14400.0
    use_scan_matching: true
    use_scan_barycenter: true
    minimum_travel_distance: 0.2
    minimum_travel_heading: 0.15
    scan_buffer_size: 10
    scan_buffer_maximum_scan_distance: 10.0
    do_loop_closing: true
""")


def _map_base_trajectory(odom_t, odom_pose, tf_rows, scan_times, stamp_lead_s=TRANSFORM_TIMEOUT_S):
    """Base trajectory at scan times: map->odom (stamps moved back by stamp_lead_s, see TRANSFORM_TIMEOUT_S)
    composed with odom->base."""
    if len(tf_rows) < 2:
        raise RuntimeError("SLAM Toolbox did not publish enough map->odom transforms")
    transforms_t = np.asarray([int(row[0]) for row in tf_rows], dtype=np.int64) - int(round(stamp_lead_s * 1e9))
    transforms_pose = np.asarray([[float(v) for v in row[1:4]] for row in tf_rows], dtype=float)
    order = np.argsort(transforms_t, kind="stable")
    transforms_t, transforms_pose = transforms_t[order], transforms_pose[order]
    keep = np.concatenate((np.diff(transforms_t) > 0, [True]))
    transforms_t, transforms_pose = transforms_t[keep], transforms_pose[keep]
    if len(transforms_t) < 2:
        raise RuntimeError("SLAM Toolbox map->odom transforms have fewer than two distinct timestamps")

    odom_yaw = np.unwrap(odom_pose[:, 2])
    map_yaw = np.unwrap(transforms_pose[:, 2])
    t = np.asarray(scan_times, dtype=np.int64)
    valid = ((t >= max(int(odom_t[0]), int(transforms_t[0]))) &
             (t <= min(int(odom_t[-1]), int(transforms_t[-1]))))
    t = t[valid]
    if len(t) < 2:
        raise RuntimeError("SLAM Toolbox output overlaps fewer than two scan timestamps")
    odom_rel = (odom_t - odom_t[0]) / 1e9
    t_odom_rel = (t - odom_t[0]) / 1e9
    map_rel = (transforms_t - transforms_t[0]) / 1e9
    t_map_rel = (t - transforms_t[0]) / 1e9
    odom_x = np.interp(t_odom_rel, odom_rel, odom_pose[:, 0])
    odom_y = np.interp(t_odom_rel, odom_rel, odom_pose[:, 1])
    odom_th = np.interp(t_odom_rel, odom_rel, odom_yaw)
    map_x = np.interp(t_map_rel, map_rel, transforms_pose[:, 0])
    map_y = np.interp(t_map_rel, map_rel, transforms_pose[:, 1])
    map_th = np.interp(t_map_rel, map_rel, map_yaw)
    c, s = np.cos(map_th), np.sin(map_th)
    x = map_x + c * odom_x - s * odom_y
    y = map_y + s * odom_x + c * odom_y
    yaw = map_th + odom_th
    return [(int(ti), float(xi), float(yi), 0.0, 0.0, 0.0,
             float(math.sin(theta / 2)), float(math.cos(theta / 2)))
            for ti, xi, yi, theta in zip(t, x, y, yaw)]


def _read_graph_nodes(path):
    """graph_nodes.csv from runtime/slam_toolbox_export_graph: (t_ns, corrected (n,3), odometric (n,3)), time order."""
    rows = [line.split(",") for line in Path(path).read_text().splitlines()[1:] if line.strip()]
    if len(rows) < 2:
        raise RuntimeError(f"{path}: SLAM Toolbox pose graph has fewer than two scans")
    a = np.asarray([[float(v) for v in r[1:]] for r in rows], dtype=float)
    a = a[np.argsort(a[:, 0], kind="stable")]
    return np.round(a[:, 0] * 1e9).astype(np.int64), a[:, 1:4], a[:, 4:7]


def _se2(p):
    c, s_ = math.cos(p[2]), math.sin(p[2])
    return np.array([[c, -s_, p[0]], [s_, c, p[1]], [0.0, 0.0, 1.0]])


def _final_trajectory(odom_t, odom_pose, node_t, corrected, odometric, scan_times):
    """Final (loop-closed) base trajectory at scan times. SLAM Toolbox optimises only the scans it keeps (graph
    nodes); every scan time takes the correction map <- odom of its nearest node in time, corrected * odometric^-1,
    applied to the wheel-odometry pose at that time (the same odometry SLAM Toolbox read through TF). Returns rows and
    the largest gap between a node's odometric pose and the odometry it was read from (a consistency check)."""
    t = np.asarray(scan_times, dtype=np.int64)
    t = t[(t >= odom_t[0]) & (t <= odom_t[-1])]
    if len(t) < 2:
        raise RuntimeError("SLAM Toolbox graph overlaps fewer than two scan timestamps")
    rel = (odom_t - odom_t[0]) / 1e9
    yaw = np.unwrap(odom_pose[:, 2])

    def odom_at(ts):
        r = (np.asarray(ts, dtype=np.int64) - odom_t[0]) / 1e9
        return np.stack([np.interp(r, rel, odom_pose[:, 0]), np.interp(r, rel, odom_pose[:, 1]),
                         np.interp(r, rel, yaw)], axis=1)

    inside = (node_t >= odom_t[0]) & (node_t <= odom_t[-1])
    check = odom_at(node_t[inside]) - odometric[inside]
    check[:, 2] = (check[:, 2] + math.pi) % (2 * math.pi) - math.pi
    max_odom_gap = float(np.max(np.hypot(check[:, 0], check[:, 1]))) if inside.any() else float("nan")
    corrections = [_se2(c) @ np.linalg.inv(_se2(o)) for c, o in zip(corrected, odometric)]
    j = np.clip(np.searchsorted(node_t, t), 1, len(node_t) - 1)
    nearest = np.where(np.abs(t - node_t[j - 1]) <= np.abs(node_t[j] - t), j - 1, j)
    rows = []
    for ti, k, o in zip(t, nearest, odom_at(t)):
        m = corrections[k] @ _se2(o)
        theta = math.atan2(m[1, 0], m[0, 0])
        rows.append((int(ti), float(m[0, 2]), float(m[1, 2]), 0.0, 0.0, 0.0,
                     math.sin(theta / 2), math.cos(theta / 2)))
    return rows, max_odom_gap


def run(robot_dir: Path, robot: str, out: Path, cfg: dict):
    out = Path(out)
    out.mkdir(parents=True, exist_ok=True)
    inp = (Path(cfg["inputs_root"]) if cfg.get("inputs_root") else out.parents[1] / "inputs") / robot
    if cfg.get("cached_inputs_only"):
        # SLAM Toolbox only consumes scans.npz and odom_reint.tum; the bag was needed for two message definitions
        # (now in runtime/msgdefs) and the cache check. Lets a rerun go where the cached inputs are but the bags
        # are not (inputs.json still records which bag they were built from).
        missing = [f for f in ("inputs.json", "scans.npz", "odom_reint.tum") if not (inp / f).is_file()]
        if missing:
            raise FileNotFoundError(f"{robot}: cached_inputs_only but {inp} lacks {missing}")
        bag = None
        scans = dict(np.load(inp / "scans.npz"))
    else:
        shared.build(Path(robot_dir), robot, inp, cfg.get("preprocessing"))
        bag = robot_bag(Path(robot_dir))
        scans = lidar.extract(None if (inp / "scans.npz").is_file() else bag, inp)
    odom_t, odom_pose = _read_odom(inp / "odom_reint.tum")
    if not np.isfinite(odom_pose).all():
        raise ValueError(f"{robot}: corrected wheel odometry contains non-finite poses")
    if not np.isfinite(scans["ranges"]).any():
        raise ValueError(f"{robot}: lidar scans contain no finite range returns")
    scan_t = np.asarray(scans["t_ns"], dtype=np.int64)
    if len(scan_t) < 2 or np.any(np.diff(scan_t) <= 0):
        raise ValueError(f"{robot}: lidar scans need at least two strictly increasing timestamps")
    reg_path = Path(cfg.get("registry") or PUB / "pipeline" / "robots.json")
    registry = json.loads(reg_path.read_text())
    domain_id = _ros_domain_id(robot, registry, cfg.get("ros_domain_id_base", ROS_DOMAIN_ID_BASE))
    try:
        cad = registry["cad_base_to_sensor"]["laser"]["xyz"]
        mount_xyz = [float(value) for value in cad]
    except (KeyError, TypeError, ValueError, IndexError) as exc:
        raise ValueError(f"{reg_path}: missing valid cad_base_to_sensor.laser.xyz for {robot}") from exc

    lidar_cfg = {**lidar.DEFAULTS, **cfg.get("lidar_calibration", {})}
    odom_model = SimpleNamespace(t=odom_t, pose=odom_pose, kf=np.arange(len(odom_t)))
    calibrator = lidar.LidarRobot(odom_model, scans, mount_xyz[:2], lidar_cfg)
    own = calibrator.calibrate()
    min_pairs = int(lidar_cfg["min_calib_pairs"])
    max_rms = math.radians(float(lidar_cfg["max_calib_rot_rms_deg"]))
    cal_dir = cfg.get("lidar_calibration_dir", LIDAR_CAL_DIR)
    t0_s, t1_s = float(scan_t[0]) / 1e9, float(scan_t[-1]) / 1e9
    own_ok = not (own["mirror"] is None or own["pairs"] < min_pairs or own["rot_rms_rad"] > max_rms)
    mocap = lidar_cal.heading(robot, t0_s, t1_s, cal_dir) if cal_dir else None
    if mocap is None and not own_ok and cal_dir:
        mocap = lidar_cal.cross_session(robot, t0_s, t1_s, cal_dir)
    this_run = {k: own[k] for k in ("mirror", "phi_rad", "pairs", "rot_rms_rad")}
    if mocap is not None:
        calibration = {**own, **mocap, "this_run_fit": this_run}
    else:
        calibration = {**own, "source": "this run's scan/odometry hand-eye fit"}
    if mocap is None and not own_ok:
        raise SystemExit(
            f"{robot}: lidar hand-eye calibration unusable "
            f"(pairs={calibration['pairs']}, rotation_rms_deg="
            f"{math.degrees(calibration['rot_rms_rad']):.3f}, required={min_pairs} pairs/"
            f"{math.degrees(max_rms):.3f} deg)"
        )
    calibration["mount_xyz_m"] = mount_xyz
    (out / "base_to_laser.json").write_text(json.dumps({
        "translation": mount_xyz,
        "yaw_rad": calibration["phi_rad"],
    }) + "\n")

    min_range = float(cfg.get("min_range_m", lidar_cfg["self_radius_m"]))
    max_range = float(cfg.get("max_range_m", min(8.0, float(scans["range_max"]))))
    if not (math.isfinite(min_range) and math.isfinite(max_range) and 0 <= min_range < max_range):
        raise ValueError("adapter min_range_m and max_range_m must be finite with 0 <= min < max")
    rate = float(cfg.get("rate", 1.0))
    if not math.isfinite(rate) or rate <= 0:
        raise ValueError("adapter rate must be a positive finite number")

    input_dir = out / "ros_input"
    n_messages = _build_input(bag, scans, odom_t, odom_pose, calibration, input_dir, min_range, max_range)
    params = out / "slam_toolbox.yaml"
    _write_params(params, min_range, max_range, cfg.get("slam_params"))
    sif = Path(cfg.get("sif") or Path.home() / "orkar/sif/swarmslam.sif")
    binds = cfg.get("binds", ["/scratch0"])
    if not isinstance(binds, list) or not all(isinstance(path, str) and Path(path).exists() for path in binds):
        raise ValueError("adapter binds must be a list of existing host paths")
    cmd = ["singularity", "exec", "--cleanenv"]
    for path in binds:
        cmd.extend(("--bind", path))
    cmd.extend((str(sif), "bash", str(RUNTIME_DIR / "slam_toolbox_run.sh"),
                str(out), str(rate), str(domain_id)))
    result = subprocess.run(cmd, capture_output=True, text=True)
    (out / "runtime.log").write_text(result.stdout + result.stderr)
    if result.returncode != 0:
        raise RuntimeError(f"SLAM Toolbox runner exit {result.returncode}: {(result.stdout + result.stderr)[-600:]}")

    meta = {"algorithm": NAME, "robot": robot, "frame": "base", "up_axis": [0, 0, 1],
            "forward_axis": [1, 0, 0], "metric": True, "planar": True}
    # scored: the final pose graph after the run (loop closures correct earlier poses, as for ORB-SLAM3's offline
    # final trajectory)
    node_t, corrected, odometric = _read_graph_nodes(out / "graph_nodes.csv")
    poses, max_odom_gap = _final_trajectory(odom_t, odom_pose, node_t, corrected, odometric, scans["t_ns"])
    tum.write(out, poses, {**meta, "source": "SLAM Toolbox final pose graph (serialize_map) after the run; each scan "
                                             "time carried from its nearest graph node along re-integrated wheel odometry"})
    # kept for reference, not scored: the online estimate (map->odom TF as published during the run)
    tf_rows = json.loads((out / "map_to_odom.json").read_text())
    online = _map_base_trajectory(odom_t, odom_pose, tf_rows, scans["t_ns"])
    tum.write(out / "online", online, {**meta, "source": "SLAM Toolbox online map->odom TF composed with re-integrated "
                                                         "wheel odometry (not scored)"})
    node_log = out / "node.log"
    dropped = node_log.read_text(errors="replace").count("dropping message") if node_log.is_file() else None
    info = {"poses": len(poses), "scans": int(len(scans["t_ns"])), "odom_poses": len(odom_t),
            "scans_dropped_by_message_filter": dropped,
            "input_messages": n_messages, "map_to_odom_samples": len(tf_rows),
            "map_to_odom_stamp_lead_s": TRANSFORM_TIMEOUT_S, "graph_nodes": int(len(node_t)),
            "graph_node_odometry_max_gap_m": max_odom_gap, "online_poses": len(online),
            "scored_trajectory": "final pose graph",
            "lidar_calibration": calibration, "min_range_m": min_range, "max_range_m": max_range,
            "playback_rate": rate, "ros_domain_id": domain_id,
            "inputs": "cached only (no bag)" if bag is None else "built from the bag"}
    (out / "slam_toolbox.json").write_text(json.dumps(info, indent=1) + "\n")
    return info
