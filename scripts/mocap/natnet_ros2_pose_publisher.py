#!/usr/bin/env python3
"""Publish an OptiTrack NatNet rigid body into ROS 2 as PoseStamped."""

import argparse
import socket
import sys
import time
from dataclasses import dataclass
from typing import Dict, List

try:
    import rclpy
    from geometry_msgs.msg import PoseStamped
    from rclpy.node import Node
    from rclpy.qos import qos_profile_sensor_data
except ImportError:
    print("Missing ROS 2 Python packages. Run this through the Pixi ROS 2 environment.", file=sys.stderr)
    raise

try:
    from natnet_sdk_client import NatNetClient

    NATNET_BACKEND = "OptiTrack NatNet SDK 4.4 PythonClient"
except ImportError:
    try:
        from natnet_client import NatNetClient
        from natnet import NatNetError

        NATNET_BACKEND = "python-natnet compatibility client"
    except ImportError:
        print(
            "Missing OptiTrack NatNet SDK 4.4 and fallback package 'natnet'.",
            file=sys.stderr,
        )
        raise
    RECOVERABLE_NATNET_ERRORS = (NatNetError, OSError, RuntimeError, TimeoutError)
else:
    RECOVERABLE_NATNET_ERRORS = (OSError, RuntimeError, TimeoutError)


def guess_local_ip(server):
    sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    try:
        sock.connect((server, 1510))
        return sock.getsockname()[0]
    finally:
        sock.close()


@dataclass(frozen=True)
class RigidBodyTarget:
    name: str
    topic: str


def parse_target(value: str) -> RigidBodyTarget:
    name, separator, topic = value.partition("=")
    if not separator or not name or not topic.startswith("/"):
        raise argparse.ArgumentTypeError(
            "rigid body must use NAME=/absolute/topic, for example "
            "rigid_body=/ground_truth/robot/pose"
        )
    return RigidBodyTarget(name=name, topic=topic)


class NatNetPosePublisher(Node):
    def __init__(self, args, local_ip):
        super().__init__("natnet_ros2_pose_publisher")
        self.args = args
        self.local_ip = local_ip
        self.targets: List[RigidBodyTarget] = args.targets
        self.target_by_name = {target.name: target for target in self.targets}
        self.name_by_id: Dict[int, str] = {}
        self.printed_defs = False
        self.pose_publishers = {
            target.name: self.create_publisher(
                PoseStamped,
                target.topic,
                qos_profile_sensor_data,
            )
            for target in self.targets
        }
        self.published = {target.name: 0 for target in self.targets}
        self.last_status = 0.0
        self.last_modeldef_request = 0.0
        self.connected_at = 0.0
        self.last_frame_at = 0.0
        self.last_target_pose_at = 0.0
        self.last_slow_publish_warning_at = 0.0

        self.client = self.create_natnet_client()

    def create_natnet_client(self):
        client = NatNetClient(
            server_ip_address=self.args.server,
            local_ip_address=self.local_ip,
            use_multicast=self.args.multicast,
        )
        client.on_data_description_received_event.handlers.append(self.on_descriptions)
        client.on_data_frame_received_event.handlers.append(self.on_frame)
        return client

    def connect(self):
        self.client.connect(timeout=3.0)
        self.connected_at = time.monotonic()
        # Model definitions are session metadata. Keep the last valid ID map
        # across a transport reconnect instead of asking Motive to resend it.
        # Some Motive/NatNet combinations intermittently truncate a repeated
        # model-definition response while pose frames remain valid.
        if not self.name_by_id:
            self.request_modeldef()
        self.get_logger().info(
            "Publishing %d NatNet rigid body target(s) from %s"
            % (len(self.targets), self.args.server)
        )
        self.get_logger().info("NatNet client: %s" % NATNET_BACKEND)
        for target in self.targets:
            self.get_logger().info("  %s -> %s" % (target.name, target.topic))
        self.get_logger().info("Local interface: %s" % self.local_ip)

    def close(self):
        self.client.shutdown()

    def reconnect(self):
        self.close()
        self.connected_at = 0.0
        self.last_frame_at = 0.0
        self.last_target_pose_at = 0.0
        self.client = self.create_natnet_client()
        self.connect()

    def request_modeldef(self):
        self.client.request_modeldef()
        self.last_modeldef_request = time.monotonic()

    def update(self):
        self.client.update_sync()
        now = time.monotonic()
        if not self.name_by_id and now - self.last_modeldef_request >= 2.0:
            self.request_modeldef()
        elif (self.args.modeldef_refresh_sec > 0
              and now - self.last_modeldef_request >= self.args.modeldef_refresh_sec):
            # Assets re-created or re-enabled in Motive get new ids; without a
            # refresh this process kept publishing nothing for them until it
            # was restarted (and restarting it forces a router restart too).
            self.request_modeldef()
        if now - self.connected_at >= self.args.frame_timeout:
            if not self.last_frame_at or now - self.last_frame_at > self.args.frame_timeout:
                raise RuntimeError(
                    "NatNet frames stopped for more than %.1fs" % self.args.frame_timeout
                )
            if not self.last_target_pose_at or now - self.last_target_pose_at > self.args.frame_timeout:
                raise RuntimeError(
                    "no tracked target pose for more than %.1fs" % self.args.frame_timeout
                )

    def on_descriptions(self, desc):
        received = {
            int(rb.id_num): str(rb.name)
            for rb in desc.rigid_bodies
            if rb.name is not None
        }
        if self.name_by_id:
            self.merge_descriptions(received)
        else:
            self.name_by_id = received
        if self.printed_defs:
            return

        self.get_logger().info("NatNet rigid bodies:")
        for rb in desc.rigid_bodies:
            marker_count = len(rb.markers) if rb.markers is not None else 0
            self.get_logger().info(
                "  name=%s id=%s markers=%d" % (rb.name, rb.id_num, marker_count)
            )
        available_names = set(self.name_by_id.values())
        for target in self.targets:
            if target.name not in available_names:
                self.get_logger().warning(
                    "Requested rigid body '%s' is not in model definitions." % target.name
                )
        self.printed_defs = True

    def merge_descriptions(self, received):
        """Apply a refreshed model-definition response conservatively.

        Target bodies follow their name: a re-created asset moves to its new id
        and the stale id is dropped. A target that is simply absent from one
        response keeps its previous id, because some Motive/NatNet versions
        truncate repeated responses while pose frames stay valid; losing the
        mapping then would silently stop publishing a tracked robot.
        """
        old_id_by_name = {name: rb_id for rb_id, name in self.name_by_id.items()}
        new_id_by_name = {name: rb_id for rb_id, name in received.items()}
        merged = dict(received)
        for target in self.targets:
            old_id = old_id_by_name.get(target.name)
            new_id = new_id_by_name.get(target.name)
            if new_id is None and old_id is not None:
                if old_id not in received:
                    merged[old_id] = target.name  # keep publishing through a short response
                else:
                    self.get_logger().warning(
                        "Rigid body '%s' is absent and id %d now belongs to '%s'; dropping stale mapping"
                        % (target.name, old_id, received[old_id])
                    )
            elif old_id is not None and new_id is not None and old_id != new_id:
                self.get_logger().warning(
                    "Rigid body '%s' changed id %d -> %d (re-created in Motive); following the new asset"
                    % (target.name, old_id, new_id)
                )
            elif old_id is None and new_id is not None:
                self.get_logger().info(
                    "Rigid body '%s' is now in the model definitions (id %d)" % (target.name, new_id)
                )
        # One name must map to exactly one id.
        seen = set()
        for rb_id in sorted(merged, key=lambda i: (merged[i] in new_id_by_name and new_id_by_name[merged[i]] != i)):
            name = merged[rb_id]
            if name in seen:
                merged.pop(rb_id)
            else:
                seen.add(name)
        self.name_by_id = merged

    def on_frame(self, frame):
        if not rclpy.ok():
            return
        now = time.monotonic()
        self.last_frame_at = now
        published_names = []
        stamp = self.get_clock().now().to_msg()
        for rb in frame.rigid_bodies:
            name = self.name_by_id.get(int(rb.id_num))
            if name not in self.target_by_name:
                continue
            if not rb.tracking_valid and not self.args.publish_untracked:
                continue

            msg = PoseStamped()
            msg.header.stamp = stamp
            msg.header.frame_id = self.args.frame_id
            msg.pose.position.x = float(rb.pos[0])
            msg.pose.position.y = float(rb.pos[1])
            msg.pose.position.z = float(rb.pos[2])
            msg.pose.orientation.x = float(rb.rot[0])
            msg.pose.orientation.y = float(rb.rot[1])
            msg.pose.orientation.z = float(rb.rot[2])
            msg.pose.orientation.w = float(rb.rot[3])
            publish_started = time.monotonic()
            self.pose_publishers[name].publish(msg)
            publish_elapsed = time.monotonic() - publish_started
            if (
                publish_elapsed >= 0.05
                and now - self.last_slow_publish_warning_at >= 2.0
            ):
                self.get_logger().warning(
                    "Slow DDS pose publish for %s: %.3fs"
                    % (name, publish_elapsed)
                )
                self.last_slow_publish_warning_at = now
            self.published[name] += 1
            published_names.append(name)

        if published_names:
            self.last_target_pose_at = now
        now = time.monotonic()
        if now - self.last_status >= self.args.status_period:
            counts = ", ".join(
                "%s=%d" % (target.name, self.published[target.name])
                for target in self.targets
            )
            self.get_logger().info("Published poses: %s" % counts)
            self.last_status = now


def parse_args(argv=None):
    parser = argparse.ArgumentParser(description="Publish a NatNet rigid body as ROS 2 PoseStamped.")
    parser.add_argument("--server", required=True,
                        help="Motive/NatNet server IP")
    parser.add_argument("--local", default=None,
                        help="Local interface IP. Defaults to auto-detect.")
    parser.add_argument("--name", help="Rigid body name to publish")
    parser.add_argument("--topic", help="ROS 2 PoseStamped output topic")
    parser.add_argument(
        "--rigid-body",
        action="append",
        type=parse_target,
        default=[],
        metavar="NAME=/TOPIC",
        help="Rigid body/topic mapping. Repeat for a fleet. Overrides --name/--topic.",
    )
    parser.add_argument("--frame-id", default="world",
                        help="PoseStamped header frame_id")
    parser.add_argument("--multicast", action="store_true",
                        help="Use multicast data reception instead of unicast")
    parser.add_argument("--publish-untracked", action="store_true",
                        help="Publish poses even when NatNet marks tracking invalid")
    parser.add_argument("--status-period", type=float, default=2.0,
                        help="Console status print period in seconds")
    parser.add_argument("--frame-timeout", type=float, default=5.0,
                        help="Reconnect when NatNet or tracked target frames stop this long")
    parser.add_argument("--reconnect-delay", type=float, default=1.0,
                        help="Delay before reconnecting after a NatNet outage; 0 disables recovery")
    parser.add_argument("--poll-period", type=float, default=0.01,
                        help="NatNet socket poll period in seconds")
    parser.add_argument("--modeldef-refresh-sec", type=float, default=5.0,
                        help="Re-request Motive model definitions this often so re-created or "
                             "re-enabled assets are followed without a restart; 0 disables")
    args = parser.parse_args(argv)
    if args.rigid_body:
        if args.name or args.topic:
            parser.error("use either --rigid-body or --name/--topic, not both")
        args.targets = args.rigid_body
    else:
        if not args.name or not args.topic:
            parser.error("provide --rigid-body NAME=/TOPIC or both --name and --topic")
        if not args.topic.startswith("/"):
            parser.error("--topic must be an absolute ROS topic")
        args.targets = [RigidBodyTarget(args.name, args.topic)]
    names = [target.name for target in args.targets]
    topics = [target.topic for target in args.targets]
    if len(names) != len(set(names)):
        parser.error("duplicate rigid-body name")
    if len(topics) != len(set(topics)):
        parser.error("duplicate output topic")
    if args.frame_timeout <= 0:
        parser.error("--frame-timeout must be positive")
    if args.poll_period <= 0:
        parser.error("--poll-period must be positive")
    if args.reconnect_delay < 0:
        parser.error("--reconnect-delay must be non-negative")
    if args.modeldef_refresh_sec < 0:
        parser.error("--modeldef-refresh-sec must be non-negative")
    return args


def main(argv=None):
    args = parse_args(argv)
    local_ip = args.local or guess_local_ip(args.server)

    rclpy.init(args=None)
    node = NatNetPosePublisher(args, local_ip)
    try:
        node.connect()
        while rclpy.ok():
            try:
                node.update()
                time.sleep(args.poll_period)
            except RECOVERABLE_NATNET_ERRORS as exc:
                if args.reconnect_delay == 0:
                    raise
                node.get_logger().warning(
                    "NatNet input unavailable (%s); reconnecting in %.1fs"
                    % (exc, args.reconnect_delay)
                )
                time.sleep(args.reconnect_delay)
                while rclpy.ok():
                    try:
                        node.reconnect()
                        node.get_logger().info("NatNet input reconnected")
                        break
                    except RECOVERABLE_NATNET_ERRORS as reconnect_exc:
                        node.get_logger().warning(
                            "NatNet reconnect failed (%s); retrying in %.1fs"
                            % (reconnect_exc, args.reconnect_delay)
                        )
                        time.sleep(args.reconnect_delay)
    except KeyboardInterrupt:
        pass
    finally:
        node.close()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
