"""Convert one archived Gazebo robot slot to a sensor-only ROS 2 MCAP."""
import argparse
from collections import Counter
from pathlib import Path
import re

from mcap.reader import NonSeekingReader
from mcap_ros2.writer import Writer


RGB = "/camera/color/image_raw"
ALIGNED = "/camera/aligned_depth_to_color/image_raw"
COLOR_INFO = "/camera/color/camera_info"
COLOR_FRAME = "camera_color_optical_frame"
SENSOR = "sensor_msgs/msg/"

HEADER = """
================================================================================
MSG: std_msgs/msg/Header
builtin_interfaces/Time stamp
string frame_id
================================================================================
MSG: builtin_interfaces/msg/Time
int32 sec
uint32 nanosec
"""

SCHEMAS = {
    "Image": """std_msgs/Header header
uint32 height
uint32 width
string encoding
uint8 is_bigendian
uint32 step
uint8[] data
""",
    "CameraInfo": """std_msgs/Header header
uint32 height
uint32 width
string distortion_model
float64[] d
float64[9] k
float64[9] r
float64[12] p
uint32 binning_x
uint32 binning_y
sensor_msgs/RegionOfInterest roi
================================================================================
MSG: sensor_msgs/msg/RegionOfInterest
uint32 x_offset
uint32 y_offset
uint32 height
uint32 width
bool do_rectify
""",
    "LaserScan": """std_msgs/Header header
float32 angle_min
float32 angle_max
float32 angle_increment
float32 time_increment
float32 scan_time
float32 range_min
float32 range_max
float32[] ranges
float32[] intensities
""",
    "Imu": """std_msgs/Header header
geometry_msgs/Quaternion orientation
float64[9] orientation_covariance
geometry_msgs/Vector3 angular_velocity
float64[9] angular_velocity_covariance
geometry_msgs/Vector3 linear_acceleration
float64[9] linear_acceleration_covariance
================================================================================
MSG: geometry_msgs/msg/Quaternion
float64 x
float64 y
float64 z
float64 w
================================================================================
MSG: geometry_msgs/msg/Vector3
float64 x
float64 y
float64 z
""",
}


def records(source, profile, topics, window_ns=None, start_offset_ns=0):
    with source.open("rb") as stream:
        reader = NonSeekingReader(stream, validate_crcs=True, record_size_limit=64 * 1024**2)
        if reader.get_header().profile != profile:
            raise ValueError(f"{source}: expected MCAP profile {profile}")
        stream.seek(0)
        reader = NonSeekingReader(stream, validate_crcs=True, record_size_limit=64 * 1024**2)
        start = None
        for schema, channel, record in reader.iter_messages(topics=topics, log_time_order=False):
            if start is None:
                start = record.log_time + start_offset_ns
            if record.log_time < start:
                continue
            if window_ns is not None and record.log_time >= start + window_ns:
                break
            yield schema, channel, record


def header(stamp, frame):
    sec, ns = divmod(stamp, 10**9)
    return {"stamp": {"sec": sec, "nanosec": ns}, "frame_id": frame}


def payload(kind, m, hdr):
    if kind in ("rgb", "depth"):
        from gz.msgs10.image_pb2 import PixelFormatType

        expected, encoding, stride = (
            ("RGB_INT8", "rgb8", 3) if kind == "rgb" else ("R_FLOAT32", "32FC1", 4)
        )
        if (PixelFormatType.Name(m.pixel_format_type) != expected or
                m.step != m.width * stride or len(m.data) != m.step * m.height):
            raise ValueError(f"unexpected Gazebo {kind} format")
        return dict(header=hdr, height=m.height, width=m.width, encoding=encoding,
                    step=m.step, data=m.data, is_bigendian=0)
    if kind == "info":
        if (len(m.intrinsics.k), len(m.rectification_matrix), len(m.projection.p)) != (9, 9, 12):
            raise ValueError("incomplete Gazebo CameraInfo")
        return dict(header=hdr, height=m.height, width=m.width, distortion_model="plumb_bob",
                    d=list(m.distortion.k), k=list(m.intrinsics.k), r=list(m.rectification_matrix),
                    p=list(m.projection.p), binning_x=0, binning_y=0,
                    roi=dict(x_offset=0, y_offset=0, height=0, width=0, do_rectify=False))
    if kind == "scan":
        if m.vertical_count != 1 or len(m.ranges) != m.count:
            raise ValueError("expected a planar Gazebo range scan")
        return dict(header=hdr, angle_min=m.angle_min, angle_max=m.angle_max,
                    angle_increment=m.angle_step, time_increment=0.0, scan_time=0.0,
                    range_min=m.range_min, range_max=m.range_max, ranges=list(m.ranges),
                    intensities=list(m.intensities))
    # Do not expose Gazebo's ideal orientation or the scan's world pose to an estimator.
    def vector(v):
        return dict(x=v.x, y=v.y, z=v.z)

    return dict(header=hdr, orientation=dict(x=0.0, y=0.0, z=0.0, w=1.0),
                orientation_covariance=[-1.0] + [0.0]*8,
                angular_velocity=vector(m.angular_velocity),
                angular_velocity_covariance=list(m.angular_velocity_covariance.data) or [0.0]*9,
                linear_acceleration=vector(m.linear_acceleration),
                linear_acceleration_covariance=list(m.linear_acceleration_covariance.data) or [0.0]*9)


def convert(source, slot, output, window_ns=None, start_offset_ns=0, streams=None):
    from gz.msgs10.camera_info_pb2 import CameraInfo
    from gz.msgs10.image_pb2 import Image
    from gz.msgs10.imu_pb2 import IMU
    from gz.msgs10.laserscan_pb2 import LaserScan

    if not re.fullmatch(r"r[0-9]{2}", slot):
        raise ValueError("expected one Gazebo robot slot, e.g. r01")
    topics = {f"/orkar_sim/{slot}/{suffix}": entry for suffix, entry in (
        ("rgbd/image", ("rgb", Image, "Image", RGB, COLOR_FRAME)),
        ("rgbd/depth_image", ("depth", Image, "Image", ALIGNED, COLOR_FRAME)),
        ("rgbd/camera_info", ("info", CameraInfo, "CameraInfo", COLOR_INFO, COLOR_FRAME)),
        ("scan", ("scan", LaserScan, "LaserScan", "/scan", "laser_frame")),
        ("imu", ("imu", IMU, "Imu", "/imu", "base_imu_frame")),
    )}
    if streams is not None:
        topics = {name: entry for name, entry in topics.items() if entry[0] in streams}
    counts, latest = Counter(), {}
    with output.open("xb") as stream:
        try:
            writer = Writer(stream, chunk_size=4*1024**2)
            writer.add_metadata("orkar", {"source": "gazebo", "slot": slot,
                                           "scope": "sensor-only; synthetic time"})
            ros_schemas = {k: writer.register_msgdef(SENSOR+k, d+HEADER) for k, d in SCHEMAS.items()}
            for schema, channel, record in records(source, "gz-protobuf", topics, window_ns,
                                                    start_offset_ns):
                kind, cls, typ, topic, frame = topics[channel.topic]
                if not schema or schema.name != cls.DESCRIPTOR.full_name or channel.message_encoding != "protobuf":
                    raise ValueError(f"unexpected Gazebo schema: {channel.topic}")
                msg = cls.FromString(record.data)
                stamp = msg.header.stamp
                ns = stamp.sec*10**9 + stamp.nsec
                if (not msg.header.HasField("stamp") or not 0 <= stamp.nsec < 10**9
                        or ns != record.log_time or ns != record.publish_time
                        or ns <= latest.get(topic, 0)):
                    raise ValueError(f"invalid or non-increasing stamp: {channel.topic}")
                writer.write_message(topic, ros_schemas[typ], payload(kind, msg, header(ns, frame)), ns, ns)
                counts[topic] += 1
                latest[topic] = ns
            missing = {entry[3] for entry in topics.values()} - counts.keys()
            if not counts or streams is not None and missing:
                raise ValueError(f"missing archived sensor data for {slot}: {sorted(missing)}")
            writer.finish()
        except BaseException:
            output.unlink()
            raise
    return dict(counts)


def seconds_to_ns(value):
    import math

    seconds = float(value)
    if not math.isfinite(seconds) or seconds < 0.001:
        raise argparse.ArgumentTypeError("window must be finite and at least 1 ms")
    return round(seconds*10**9)


if __name__ == "__main__":
    cli = argparse.ArgumentParser(description=__doc__)
    cli.add_argument("source", type=Path)
    cli.add_argument("slot")
    cli.add_argument("output", type=Path)
    cli.add_argument("--seconds", type=seconds_to_ns)
    cli.add_argument("--skip-seconds", type=seconds_to_ns, default=0,
                     help="skip before the clip, relative to the first selected message")
    cli.add_argument("--streams", nargs="+", choices=("rgb", "depth", "info", "scan", "imu"),
                     help="write only these streams and require that each is present")
    args = cli.parse_args()
    print(convert(args.source, args.slot, args.output, args.seconds, args.skip_seconds, args.streams))
