"""N-agent Swarm-SLAM replay for the modular pipeline: runtime/swarmslam/replay_s2b.py (ORKAR copy, --odom-frame) with
the archived two-agent S2b restriction removed. Agents, slots and robot ids come from the manifest
(pipeline/fleet/swarmslam.py writes it: robot_id 0..N-1 in manifest order, folder <slot>-input). Timing, decoding,
frames, digests and the optical-frame odometry fix are unchanged.
"""
import argparse
from collections import Counter
from hashlib import sha256
import json
import math
import os
from pathlib import Path
import time

import cv2
import numpy as np


SUFFIXES = ("color/image_raw", "aligned_depth_to_color/image_raw",
            "color/camera_info", "odom")
# Same camera-centred, x-forward/y-left/z-up pose convention as RTAB-Map replay.
OPTICAL_ROTATION = (-0.5, 0.5, -0.5, 0.5)


def event_plan(manifest, root, ids, limit):
    agents = manifest["agents"]
    if [a["robot_id"] for a in agents] != list(range(len(agents))) or len({a["slot"] for a in agents}) != len(agents):
        raise ValueError("manifest agents must have robot_id 0..N-1 in order and distinct slots")
    origins = set()
    events = []
    for agent in agents:
        ident, slot = agent["robot_id"], agent["slot"]
        frames = agent["frames"]
        camera = agent["pinhole"]
        if (len(frames) != agent["matched_frames"] or len(frames) < 2
                or len(camera) != 6 or not all(map(math.isfinite, camera))
                or min(camera[:2]) <= 0 or any(v <= 0 or v != int(v) for v in camera[4:])):
            raise ValueError(f"invalid calibration or frame count for {slot}")
        origins.add(frames[0]["time_ns"])
        if ident not in ids:
            continue
        folder = (root / (slot + "-input")).resolve()
        previous = 0
        for frame in frames[:limit]:
            stamp = frame["time_ns"]
            pose = frame["xyz_yaw"]
            if (type(stamp) is not int or not previous < stamp < 2**31 * 10**9
                    or len(pose) != 4 or not all(map(math.isfinite, pose))):
                raise ValueError(f"invalid pose or out-of-order stamp for {slot}")
            files = []
            for key, directory in (("color", "rgb"), ("depth", "depth")):
                expected = Path(directory) / f"{stamp}.png"
                path = folder / expected
                if Path(frame[key]) != expected or not path.resolve().is_relative_to(folder):
                    raise ValueError(f"unexpected {key} path for {slot} at {stamp}")
                files.append(path)
            events.append((stamp, ident, camera, pose, files))
            previous = stamp
    return min(origins), sorted(events, key=lambda event: event[:2])


def decode(camera, files):
    width, height = map(int, camera[4:])
    color, depth = [cv2.imdecode(np.frombuffer(data, np.uint8), cv2.IMREAD_UNCHANGED)
                    for data in files]
    if (color is None or color.shape != (height, width, 3) or color.dtype != np.uint8
            or depth is None or depth.shape != (height, width) or depth.dtype != np.uint16):
        raise ValueError("expected calibrated BGR8 and uint16 millimetre depth PNGs")
    return color.tobytes(), depth.astype("<u2", copy=False).tobytes()


def frames(manifest, root, ids, limit, send=None):
    slots = {a["robot_id"]: a["slot"] for a in manifest["agents"]}
    origin, events = event_plan(manifest, root, ids, limit)
    hashes = {ident: sha256() for ident in ids}
    counts = Counter()
    for stamp, ident, camera, pose, paths in events:
        pngs = [path.read_bytes() for path in paths]
        hashes[ident].update(json.dumps([stamp, camera, pose], separators=(",", ":")).encode())
        for png in pngs:
            hashes[ident].update(sha256(png).digest())
        # Decode every frame during replay; audit checks the first format per agent.
        pixels = decode(camera, pngs) if send is not None or not counts[ident] else None
        if send is not None:
            send(stamp, ident, camera, pose, pixels, (stamp - origin) / 1e9)
        counts[ident] += 1
    return {"scope": "publisher input evidence only, not estimator consumption or score",
            "mode": "audit" if send is None else "publish",
            "frame_limit_per_agent": limit,
            "agents": {slots[i]: {"frames": counts[i], "input_sha256": hashes[i].hexdigest()}
                       for i in ids}}


def quat_mul(a, b):
    ax, ay, az, aw = a
    bx, by, bz, bw = b
    return (aw*bx + ax*bw + ay*bz - az*by, aw*by - ax*bz + ay*bw + az*bx,
            aw*bz + ax*by - ay*bx + az*bw, aw*bw - ax*bx - ay*by - az*bz)


def publish(manifest, root, ids, limit, rate, odom_frame="link", start_at=None):
    """start_at (S6, swarm_run_netns.sh): wall-clock epoch seconds at which every per-robot publisher starts, so
    robots in separate network namespaces keep one timeline. ORKAR_NETNS=1 marks such a namespace: DDS is then not
    localhost-only (robots talk over the namespace's virtual links), but the namespace isolates it from the host."""
    netns = os.environ.get("ORKAR_NETNS") == "1"
    if (not os.environ.get("ROS_DOMAIN_ID", "").isdigit()
            or (not netns and os.environ.get("ROS_AUTOMATIC_DISCOVERY_RANGE") != "LOCALHOST"
                and os.environ.get("ROS_LOCALHOST_ONLY") != "1")
            or os.environ.get("ROS_STATIC_PEERS")):
        raise RuntimeError("set an explicit ROS_DOMAIN_ID and localhost-only DDS (or ORKAR_NETNS=1), with no static peers")
    import rclpy
    from geometry_msgs.msg import TransformStamped
    from nav_msgs.msg import Odometry
    from rclpy.duration import Duration
    from sensor_msgs.msg import CameraInfo, Image
    from tf2_ros import StaticTransformBroadcaster

    rclpy.init()
    node = rclpy.create_node("orkar_fleet_replay")
    try:
        topics = {i: tuple(node.create_publisher(kind, f"/r{i}/{suffix}", 10)
                           for kind, suffix in zip((Image, Image, CameraInfo, Odometry), SUFFIXES))
                  for i in ids}
        transforms = []
        for i in ids:
            tf = TransformStamped()
            tf.header.frame_id = f"r{i}/camera_link"
            tf.child_frame_id = f"r{i}/camera_optical"
            q = tf.transform.rotation
            q.x, q.y, q.z, q.w = OPTICAL_ROTATION
            transforms.append(tf)
        broadcaster = StaticTransformBroadcaster(node)
        broadcaster.sendTransform(transforms)
        deadline = time.monotonic() + 30
        while not all(p.get_subscription_count() for pubs in topics.values() for p in pubs):
            if time.monotonic() >= deadline:
                raise RuntimeError("timed out waiting for all four input subscribers per agent")
            rclpy.spin_once(node, timeout_sec=0.1)
        start = time.monotonic() + 2.0  # Allow the static transform to reach both TF buffers.
        if start_at is not None:
            lead = start_at - time.time()
            if lead < 2.0:
                raise RuntimeError(f"start_at is only {lead:.1f} s away; subscribers were not ready in time")
            start = time.monotonic() + lead
        max_lag = 0.0

        def send(stamp, ident, camera, pose, pixels, offset):
            nonlocal max_lag
            fx, fy, cx, cy, w, h = camera
            w, h = int(w), int(h)
            color, depth = pixels
            image = Image(width=w, height=h, encoding="bgr8", step=3*w, data=color)
            ranges = Image(width=w, height=h, encoding="16UC1", step=2*w, data=depth)
            info = CameraInfo(width=w, height=h, distortion_model="plumb_bob", d=[0.0]*5,
                              k=[fx, 0.0, cx, 0.0, fy, cy, 0.0, 0.0, 1.0],
                              r=[1.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 1.0],
                              p=[fx, 0.0, cx, 0.0, 0.0, fy, cy, 0.0, 0.0, 0.0, 1.0, 0.0])
            x, y, z, yaw = pose
            q = (0.0, 0.0, math.sin(yaw/2), math.cos(yaw/2))
            if odom_frame == "optical":
                q = quat_mul(q, OPTICAL_ROTATION)   # T_odom_optical = T_odom_link * T_link_optical (pure rotation)
            odom = Odometry(child_frame_id=f"r{ident}/camera_{'optical' if odom_frame == 'optical' else 'link'}")
            odom.pose.pose.position.x, odom.pose.pose.position.y, odom.pose.pose.position.z = x, y, z
            (odom.pose.pose.orientation.x, odom.pose.pose.orientation.y,
             odom.pose.pose.orientation.z, odom.pose.pose.orientation.w) = q
            messages = (image, ranges, info, odom)
            for msg in messages:
                msg.header.stamp.sec, msg.header.stamp.nanosec = divmod(stamp, 10**9)
                msg.header.frame_id = f"r{ident}/odom" if msg is odom else f"r{ident}/camera_optical"
            due = start + offset/rate
            time.sleep(max(0, due - time.monotonic()))
            max_lag = max(max_lag, time.monotonic() - due)
            for pub, msg in zip(topics[ident], messages):
                pub.publish(msg)

        receipt = frames(manifest, root, ids, limit, send)
        for pubs in topics.values():
            for pub in pubs:
                if not pub.wait_for_all_acked(timeout=Duration(seconds=2)):
                    raise RuntimeError("reliable publisher did not drain")
        receipt.update(ros_domain_id=int(os.environ["ROS_DOMAIN_ID"]), rate=rate, odom_frame=odom_frame,
                       max_schedule_lag_s=max_lag)
        return receipt
    finally:
        node.destroy_node()
        rclpy.shutdown()


def main():
    cli = argparse.ArgumentParser(description=__doc__)
    cli.add_argument("manifest", type=Path)
    cli.add_argument("input_root", type=Path, help="directory with <slot>-input folders")
    cli.add_argument("--agent", type=int, help="robot_id to publish; omit to send all agents")
    cli.add_argument("--max-frames", type=int, help="smoke only; first N per agent")
    cli.add_argument("--rate", type=float, default=0.5)
    cli.add_argument("--audit", action="store_true", help="fingerprint inputs without ROS")
    cli.add_argument("--start-at", type=float, help="S6: common wall-clock start (epoch s) for per-robot publishers")
    cli.add_argument("--odom-frame", choices=("link", "optical"), default="link",
                     help="frame the odometry pose is expressed for (see module docstring)")
    args = cli.parse_args()
    if not math.isfinite(args.rate) or args.rate <= 0 or (args.max_frames is not None and args.max_frames < 1):
        cli.error("rate and frame limit must be positive")
    raw = args.manifest.read_bytes()
    manifest = json.loads(raw)
    n = len(manifest["agents"])
    if args.agent is not None and not 0 <= args.agent < n:
        cli.error(f"--agent must be 0..{n - 1}")
    ids = tuple(range(n)) if args.agent is None else (args.agent,)
    inputs = manifest, args.input_root, ids, args.max_frames
    receipt = frames(*inputs) if args.audit else publish(*inputs, args.rate, args.odom_frame, args.start_at)
    receipt["manifest_sha256"] = sha256(raw).hexdigest()
    print(json.dumps(receipt, indent=2))


if __name__ == "__main__":
    main()
