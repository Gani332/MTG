"""Check and freeze matched sensor-only inputs for a two-agent Swarm-SLAM replay."""
import argparse
import csv
from decimal import Decimal
import hashlib
import json
import math
from pathlib import Path
import re


def stamp_ns(value):
    ns = Decimal(value)*10**9
    if not ns.is_finite() or ns <= 0 or ns != int(ns):
        raise ValueError(f"expected a positive nanosecond-resolution stamp: {value}")
    return int(ns)


def path_in(root, name):
    rel = Path(name)
    if rel.is_absolute() or ".." in rel.parts or not (root/rel).is_file():
        raise ValueError(f"missing or invalid RGB-D file: {name}")
    return root/rel


def digest(path):
    with path.open("rb") as file:
        h = hashlib.sha256()   # hashlib.file_digest needs Python 3.11; lab hosts run 3.9
        for chunk in iter(lambda: file.read(1 << 20), b""):
            h.update(chunk)
        return h.hexdigest()


def agent_inputs(slot, rgbd, odom, agent_id):
    if not re.fullmatch(r"r[0-9]{2}", slot):
        raise ValueError("invalid Gazebo slot")
    intrinsics = [float(v) for v in (rgbd/"calibration.txt").read_text().split()]
    if len(intrinsics) != 6 or not all(math.isfinite(v) for v in intrinsics):
        raise ValueError("missing pinhole calibration")
    if min(intrinsics[0:2]+intrinsics[4:]) <= 0:
        raise ValueError("invalid camera dimensions or focal length")
    poses = {}
    fields = ("t_s", "x_m", "y_m", "z_m", "yaw_rad")
    with odom.open() as stream:
        rows = csv.DictReader(stream)
        if tuple(rows.fieldnames or []) != fields:
            raise ValueError("expected raw RTAB-Map visual-odometry CSV schema")
        for row in rows:
            time = stamp_ns(row["t_s"])
            pose = [float(row[f]) for f in fields[1:]]
            if time <= next(reversed(poses), 0) or not all(math.isfinite(v) for v in pose):
                raise ValueError("non-increasing odometry stamps or invalid pose")
            poses[time] = pose
    selected = []
    last = 0
    frame_count = 0
    for line in (rgbd/"pairs.txt").read_text().splitlines():
        t, color, depth = line.split()
        t = stamp_ns(t)
        if t <= last:
            raise ValueError("non-increasing RGB-D stamps")
        last = t
        frame_count += 1
        path_in(rgbd, color)
        path_in(rgbd, depth)
        if t in poses:
            selected.append({"time_ns": t, "color": color, "depth": depth, "xyz_yaw": poses[t]})
    if len(selected) < 2:
        raise ValueError("need at least two RGB-D observations with exact visual odometry stamps")
    ns = f"/r{agent_id}"
    return {
        "slot": slot, "robot_id": agent_id, "namespace": ns,
        "topics": {name: f"{ns}/{topic}" for name, topic in {
            "color": "color/image_raw", "depth": "aligned_depth_to_color/image_raw",
            "info": "color/camera_info", "odometry": "odom",
        }.items()},
        "rgbd_root": str(rgbd.resolve()), "source_odometry": odom.name,
        "source_odometry_sha256": digest(odom),
        "pair_index_sha256": digest(rgbd/"pairs.txt"),
        "pinhole": intrinsics, "eligible_frames": frame_count, "matched_frames": len(selected),
        "frames": selected,
    }


def plan(specs):
    agents = [agent_inputs(slot, Path(images), Path(odom), idx)
              for idx, (slot, images, odom) in enumerate(specs)]
    if len(agents) != 2 or len({a["slot"] for a in agents}) != 2:
        raise ValueError("need two distinct agents")
    return {
        "scope": "synthetic planar input handoff; estimator not run by this command",
        "pose_source": "RTAB-Map RGB-D visual odometry, no reference or command prior",
        "pose_representation": "x, y, z and yaw; roll and pitch not recorded in this input",
        "conditions": {
            "sharing_on": {"transport": "both agents share an isolated ROS domain"},
            "sharing_off": {"transport": "one isolated ROS domain per agent"},
        },
        "agents": agents,
    }


if __name__ == "__main__":
    cli = argparse.ArgumentParser(description=__doc__)
    cli.add_argument("output", type=Path)
    cli.add_argument("--agent", nargs=3, action="append", required=True,
                     metavar=("SLOT", "RGBD_DIR", "VISUAL_ODOM_CSV"))
    args = cli.parse_args()
    result = plan(args.agent)
    with args.output.open("x") as f:
        json.dump(result, f, indent=2)
        f.write("\n")
    print(json.dumps([{k: a[k] for k in ("slot", "eligible_frames", "matched_frames")}
                      for a in result["agents"]], indent=2))
