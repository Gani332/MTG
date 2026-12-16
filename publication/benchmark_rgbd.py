"""Prepare calibrated RGB-D estimator input from a single-robot ROS 2 MCAP."""
import argparse
from collections import Counter, deque
import json
from pathlib import Path

import numpy as np
from mcap.reader import NonSeekingReader, SeekingReader
from mcap_ros2.decoder import DecoderFactory

RGB = "/camera/color/image_raw"
ALIGNED = "/camera/aligned_depth_to_color/image_raw"
COLOR_INFO = "/camera/color/camera_info"
SENSOR = "sensor_msgs/msg/"


RAW_DEPTH = "/camera/depth/image_rect_raw"
DEPTH_INFO = "/camera/depth/camera_info"
EXTRINSICS = "/camera/extrinsics/depth_to_color"
EXTRINSICS_TYPE = "realsense2_camera_msgs/msg/Extrinsics"


def stamp_ns(msg):
    stamp = msg.header.stamp
    value = stamp.sec*10**9 + stamp.nanosec
    if value <= 0 or not 0 <= stamp.nanosec < 10**9:
        raise ValueError("missing or invalid sensor header timestamp")
    return value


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


def seconds_to_ns(value):
    import math

    seconds = float(value)
    if not math.isfinite(seconds) or seconds < 0.001:
        raise argparse.ArgumentTypeError("window must be finite and at least 1 ms")
    return round(seconds*10**9)


def select_depth(path, extrinsics_from_tf=False, topic_map=None):
    with path.open("rb") as stream:
        reader = SeekingReader(stream, record_size_limit=64 * 1024**2)
        if reader.get_header().profile != "ros2":
            raise ValueError("expected ROS 2 MCAP")
        summary = reader.get_summary()
    if summary is None or summary.statistics is None:
        raise ValueError("expected a finalized MCAP with a topic summary")
    populated = {ch.topic for ch in summary.channels.values()
                 if summary.statistics.channel_message_counts.get(ch.id, 0)}
    topic_map = topic_map or {}
    rgb, color_info = topic_map.get(RGB, RGB), topic_map.get(COLOR_INFO, COLOR_INFO)
    aligned = topic_map.get(ALIGNED, ALIGNED)
    raw_depth = topic_map.get(RAW_DEPTH, RAW_DEPTH)
    depth_info = topic_map.get(DEPTH_INFO, DEPTH_INFO)
    extrinsics_topic = topic_map.get(EXTRINSICS, EXTRINSICS)
    tf_static = topic_map.get("/tf_static", "/tf_static")
    if not {rgb, color_info} <= populated:
        raise ValueError("missing colour images or colour calibration")
    if aligned in populated:
        return aligned
    if {raw_depth, depth_info, extrinsics_topic} <= populated:
        return raw_depth
    if extrinsics_from_tf and {raw_depth, depth_info, tf_static} <= populated:
        return raw_depth
    raise ValueError("need aligned depth, or raw depth plus intrinsics and depth-to-colour extrinsics")


def calibration(msg):
    k = np.array(msg.k).reshape(3, 3)
    p = np.array(msg.p).reshape(3, 4)
    r = np.array(msg.r).reshape(3, 3)
    d = np.array(msg.d, dtype=float)
    if (not msg.header.frame_id or not (0 < msg.width and 0 < msg.height)
            or msg.binning_x not in (0, 1) or msg.binning_y not in (0, 1)
            or any(getattr(msg.roi, key) for key in ("x_offset", "y_offset", "height", "width"))
            or not np.isfinite(np.concatenate((k.ravel(), p.ravel(), r.ravel(), d))).all()
            or not np.allclose(r, np.eye(3)) or not np.allclose(p[:, 3], 0)
            or not np.allclose(k[2], [0, 0, 1]) or not np.allclose(p[2], [0, 0, 1, 0])
            or any(matrix[axis, axis] <= 0 for matrix in (k, p) for axis in (0, 1))
            or len(d) not in (0, 5) or msg.distortion_model != "plumb_bob"):
        raise ValueError("unsupported calibration: expected an uncropped plumb_bob pinhole camera")
    return k, p[:, :3].copy(), d, (msg.width, msg.height), msg.header.frame_id


def extrinsics(msg):
    # The ROS RealSense driver stores the rotation in column-major order.
    rotation = np.array(msg.rotation).reshape((3, 3), order="F")
    translation = np.array(msg.translation)
    if (translation.shape != (3,) or not np.isfinite(translation).all()
            or not np.allclose(rotation.T @ rotation, np.eye(3), atol=1e-5)
            or not np.isclose(np.linalg.det(rotation), 1)):
        raise ValueError("invalid depth-to-colour rigid transform")
    transform = np.eye(4)
    transform[:3, :3], transform[:3, 3] = rotation, translation
    return transform


def _tf_matrix(transform):
    q = transform.rotation
    x, y, z, w = q.x, q.y, q.z, q.w
    n = x*x + y*y + z*z + w*w
    if not np.isclose(n, 1, atol=1e-3):
        raise ValueError("non-unit quaternion in /tf_static")
    m = np.eye(4)
    m[:3, :3] = [[1-2*(y*y+z*z), 2*(x*y-z*w), 2*(x*z+y*w)],
                 [2*(x*y+z*w), 1-2*(x*x+z*z), 2*(y*z-x*w)],
                 [2*(x*z-y*w), 2*(y*z+x*w), 1-2*(x*x+y*y)]]
    t = transform.translation
    m[:3, 3] = [t.x, t.y, t.z]
    return m


def tf_extrinsics(path, depth_frame, color_frame, topic="/tf_static"):
    """Depth-optical -> colour-optical transform from the RealSense driver's /tf_static chain.

    S4-era bags record no /camera/extrinsics/depth_to_color; the driver publishes the same factory
    extrinsics as static transforms under a shared camera root (camera_link). Only the camera-internal
    chain is used; any base -> camera transform in the bag is ignored.
    Returns T with p_color = T @ p_depth (the realsense2_camera_msgs Extrinsics convention)."""
    factory = DecoderFactory()
    parent = {}
    with path.open("rb") as stream:
        reader = SeekingReader(stream, record_size_limit=64 * 1024**2)
        for schema, channel, message in reader.iter_messages(topics=[topic]):
            decode = factory.decoder_for(channel.message_encoding, schema)
            for tr in decode(message.data).transforms:
                m = _tf_matrix(tr.transform)
                old = parent.get(tr.child_frame_id)
                if old is not None and (old[0] != tr.header.frame_id or not np.allclose(old[1], m, atol=1e-9)):
                    raise ValueError(f"conflicting /tf_static for {tr.child_frame_id}")
                parent[tr.child_frame_id] = (tr.header.frame_id, m)

    def chain(frame):
        path_, m, seen = [frame], np.eye(4), set()
        while frame in parent:
            if frame in seen:
                raise ValueError("cycle in /tf_static")
            seen.add(frame)
            up, t = parent[frame]
            m = t @ m
            frame = up
            path_.append(frame)
        return frame, m, path_

    root_d, link_from_depth, path_d = chain(depth_frame)
    root_c, link_from_color, path_c = chain(color_frame)
    if root_d != root_c or len(path_d) < 2 or len(path_c) < 2:
        raise ValueError(f"/tf_static does not connect {depth_frame} and {color_frame}")
    # Use the deepest common ancestor so a (possibly wrong) base -> camera transform cancels out exactly.
    common = next(f for f in path_d if f in path_c)
    _, root_from_common, _ = chain(common)
    inv = np.linalg.inv(root_from_common)
    transform = np.linalg.inv(inv @ link_from_color) @ (inv @ link_from_depth)
    rot = transform[:3, :3]
    if not np.allclose(rot.T @ rot, np.eye(3), atol=1e-5) or not np.isclose(np.linalg.det(rot), 1):
        raise ValueError("invalid depth-to-colour rigid transform from /tf_static")
    return transform, {"source": "/tf_static", "common_frame": common,
                       "depth_chain": path_d[:path_d.index(common)+1],
                       "color_chain": path_c[:path_c.index(common)+1],
                       "translation_m": transform[:3, 3].round(6).tolist()}


def pixels(msg, size, frame, color):
    encodings = ({"rgb8": "u1", "bgr8": "u1"} if color else
                 {"16UC1": "u2", "32FC1": "f4"})
    width, height = size
    if (msg.encoding not in encodings or (msg.width, msg.height) != size
            or msg.header.frame_id != frame or msg.is_bigendian not in (0, 1)):
        raise ValueError(f"image encoding, dimensions or optical frame mismatch: {msg.encoding}")
    dtype = np.dtype((">" if msg.is_bigendian else "<") + encodings[msg.encoding])
    channels = 3 if color else 1
    row_bytes = width*channels*dtype.itemsize
    data = bytes(msg.data)
    if msg.step < row_bytes or len(data) != height*msg.step:
        raise ValueError("invalid image stride or length")
    return (np.frombuffer(data, dtype=np.uint8).reshape(height, msg.step)[:, :row_bytes].copy()
            .view(dtype).reshape((height, width, 3) if color else (height, width)))


class Rectifier:
    def __init__(self, color, depth=None, transform=None):
        import cv2

        self.cv = cv2
        k, self.intrinsics, distortion, self.size, self.frame = color
        self.depth = depth
        self.transform = transform
        self.maps = None
        if np.any(distortion) or not np.array_equal(k, self.intrinsics):
            self.maps = cv2.initUndistortRectifyMap(k, distortion, np.eye(3), self.intrinsics,
                                                   self.size, cv2.CV_32FC1)
        if depth is not None:
            if np.any(depth[2]):
                raise ValueError("raw depth input must be rectified before registration")
            if not hasattr(getattr(cv2, "rgbd", None), "registerDepth"):
                raise ValueError("raw depth registration requires opencv-contrib-python-headless")

    def prepare(self, rgb, raw, color=True):
        cv = self.cv
        img = None
        if color:
            img = pixels(rgb, self.size, self.frame, color=True)
            if rgb.encoding == "rgb8":
                img = cv.cvtColor(img, cv.COLOR_RGB2BGR)
            if self.maps is not None:
                img = cv.remap(img, *self.maps, interpolation=cv.INTER_LINEAR)
        size, frame = self.depth[3:] if self.depth is not None else (self.size, self.frame)
        z = pixels(raw, size, frame, color=False).astype(np.float32)
        if raw.encoding == "16UC1":
            z *= .001
        z[~np.isfinite(z) | (z <= 0) | (z > 10)] = 0
        if self.depth is not None:
            z = cv.rgbd.registerDepth(self.depth[1], self.intrinsics, None, self.transform,
                                      z, self.size, depthDilation=False)
        elif self.maps is not None:
            z = cv.remap(z, *self.maps, interpolation=cv.INTER_NEAREST)
        valid = np.isfinite(z) & (z > 0) & (z <= 10)
        mm = np.rint(np.where(valid, z, 0)*1000).astype(np.uint16)
        return img, mm


def remember(measurements, topic, value):
    if topic in measurements:
        previous = measurements[topic]
        if not all(np.array_equal(a, b) for a, b in zip(previous, value)):
            raise ValueError(f"calibration changed during replay: {topic}")
    else:
        measurements[topic] = value


def export(source, output, window_ns=None, max_delta_ns=20_000_000, allow_late_calibration=False,
           extrinsics_from_tf=False, topic_map=None, depth_every=None, keep_from_ns=None):
    """depth_every=N (sparse mode, for pipeline.voxel3d only): pairing and pairs.txt are unchanged, but only the depth
    image of every N-th listed pair is computed and written, and no colour image is written. keep_from_ns: the
    camera stamp of the first pair kept by pipeline.inputs.trim_depth_warmup (inputs.json); earlier pairs are paired
    but not listed, so the list equals the trimmed full export."""
    if max_delta_ns < 0:
        raise ValueError("negative pairing tolerance")
    topic_map = topic_map or {}
    rgb_topic = topic_map.get(RGB, RGB)
    color_info_topic = topic_map.get(COLOR_INFO, COLOR_INFO)
    raw_depth_topic = topic_map.get(RAW_DEPTH, RAW_DEPTH)
    depth_info_topic = topic_map.get(DEPTH_INFO, DEPTH_INFO)
    extrinsics_topic = topic_map.get(EXTRINSICS, EXTRINSICS)
    tf_static = topic_map.get("/tf_static", "/tf_static")
    depth = select_depth(source, extrinsics_from_tf, topic_map)
    kinds = {rgb_topic: SENSOR+"Image", depth: SENSOR+"Image", color_info_topic: SENSOR+"CameraInfo"}
    tf_info = None
    if depth == raw_depth_topic:
        kinds.update({depth_info_topic: SENSOR+"CameraInfo", extrinsics_topic: EXTRINSICS_TYPE})
        if extrinsics_from_tf:
            # recorded Extrinsics messages take precedence; /tf_static is only the fallback
            with source.open("rb") as stream:
                summary = SeekingReader(stream, record_size_limit=64 * 1024**2).get_summary()
            if not any(ch.topic == extrinsics_topic and summary.statistics.channel_message_counts.get(ch.id, 0)
                       for ch in summary.channels.values()):
                del kinds[extrinsics_topic]
                tf_info = {}
    factory = DecoderFactory()
    buffers = {rgb_topic: deque(), depth: deque()}
    counts, previous, calibrations = Counter(), {}, {}
    rectifier, max_delta, pairs, valid_pixels = None, 0, 0, 0
    output.mkdir(parents=True)
    for folder in ("rgb", "depth"):
        (output/folder).mkdir()
    with (output/"pairs.txt").open("x") as associations:
        for schema, channel, record in records(source, "ros2", kinds, window_ns):
            topic = channel.topic
            if not schema or schema.name != kinds[topic] or channel.message_encoding != "cdr":
                raise ValueError(f"unexpected ROS 2 schema: {topic}")
            decode = factory.decoder_for(channel.message_encoding, schema)
            if decode is None:
                raise ValueError(f"unsupported ROS 2 message encoding: {topic}")
            msg = decode(record.data)
            if topic in buffers:
                ns = stamp_ns(msg)
                if ns <= previous.get(topic, 0):
                    raise ValueError(f"non-increasing sensor header stamps: {topic}")
                previous[topic] = ns
                counts[topic] += 1
                buffers[topic].append((ns, msg))
            else:
                value = (extrinsics(msg),) if topic == extrinsics_topic else calibration(msg)
                remember(calibrations, topic, value)
                if tf_info == {} and {color_info_topic, depth_info_topic} <= calibrations.keys():
                    transform, tf_info = tf_extrinsics(source, calibrations[depth_info_topic][4],
                                                       calibrations[color_info_topic][4], tf_static)
                    calibrations[extrinsics_topic] = (transform,)
                if rectifier is None and (kinds.keys() - buffers.keys()) <= calibrations.keys():
                    rectifier = Rectifier(calibrations[color_info_topic], calibrations.get(depth_info_topic),
                                          calibrations.get(extrinsics_topic, (None,))[0])
            rgb_queue, depth_queue = buffers[rgb_topic], buffers[depth]
            while rectifier is not None and rgb_queue and depth_queue:
                rgb_ns, rgb = rgb_queue[0]
                depth_ns, depth_msg = depth_queue[0]
                delta = rgb_ns-depth_ns
                if abs(delta) > max_delta_ns:
                    (depth_queue if delta > 0 else rgb_queue).popleft()
                    continue
                rgb_queue.popleft()
                depth_queue.popleft()
                if keep_from_ns is not None and rgb_ns < keep_from_ns:
                    counts["warmup_pairs_not_listed"] += 1
                    continue
                if keep_from_ns is not None and pairs == 0 and rgb_ns != keep_from_ns:
                    raise ValueError(f"first kept pair {rgb_ns} != recorded first_kept_camera_ns {keep_from_ns}")
                color_path, depth_path = f"rgb/{rgb_ns}.png", f"depth/{depth_ns}.png"
                if depth_every is None:
                    color_img, aligned_mm = rectifier.prepare(rgb, depth_msg)
                    writes = ((color_path, color_img), (depth_path, aligned_mm))
                elif pairs % depth_every == 0:
                    _, aligned_mm = rectifier.prepare(rgb, depth_msg, color=False)
                    writes = ((depth_path, aligned_mm),)
                    counts["depth_written"] += 1
                else:
                    writes = ()
                for name, img in writes:
                    if name == depth_path:
                        valid_pixels += np.count_nonzero(img)
                    if not rectifier.cv.imwrite(str(output/name), img,
                                                [rectifier.cv.IMWRITE_PNG_COMPRESSION, 1]):
                        raise OSError(f"could not save {name}")
                associations.write(f"{rgb_ns//10**9}.{rgb_ns%10**9:09d} {color_path} {depth_path}\n")
                pairs += 1
                max_delta = max(max_delta, abs(delta))
            if allow_late_calibration and rectifier is None:
                # opt-in: some physical bags record the one-shot calibration after the first images;
                # drop (and count) images until it arrives instead of aborting. Default behaviour unchanged.
                for key, queue in buffers.items():
                    while len(queue) > 24:
                        queue.popleft()
                        counts["skipped_before_calibration:" + key] += 1
            if True:
                # start-up stagger: one camera stream (and its camera_info) can begin seconds before the
                # other (S4: depth ~3.5 s before colour). While the partner image stream has produced nothing,
                # the early frames can never be paired; drop and count them. Once both have started, a
                # backlog is still an error.
                for key, queue in buffers.items():
                    partner = next(k for k in buffers if k != key)
                    while len(queue) > 24 and counts[partner] == 0:
                        queue.popleft()
                        counts["skipped_before_partner_stream:" + key] += 1
            if any(len(q) > 24 for q in buffers.values()):
                raise ValueError("RGB-D or calibration streams did not arrive together")
    written = pairs if depth_every is None else counts["depth_written"]
    if pairs < 2 or not valid_pixels:
        raise ValueError("need at least two RGB-D pairs with usable depth")
    k, (width, height) = rectifier.intrinsics, rectifier.size
    intrinsics = [float(k[0, 0]), float(k[1, 1]), float(k[0, 2]), float(k[1, 2]), width, height]
    (output/"calibration.txt").write_text(" ".join(map(str, intrinsics))+"\n")
    summary = {"pairs": pairs, "depth_units": "mm", "intrinsics": intrinsics,
               "depth_preparation": ("tf_static-extrinsics registration" if tf_info else
                                     "recorded-extrinsics registration") if depth == raw_depth_topic else "aligned input",
               "source_depth_topic": depth, "max_pair_delta_ns": max_delta,
               "pairing_tolerance_ns": max_delta_ns, "record_time_window_ns": window_ns,
               "rgb_frames": counts[rgb_topic], "depth_frames": counts[depth],
               "valid_depth_fraction": float(valid_pixels/(width*height*max(written, 1)))}
    if depth_every is not None:
        summary["sparse"] = {"depth_every": depth_every, "depth_written": written, "colour_written": 0,
                             "keep_from_ns": keep_from_ns,
                             "warmup_pairs_not_listed": counts["warmup_pairs_not_listed"],
                             "note": "valid_depth_fraction is over the written depth images only"}
    if tf_info:
        summary["depth_to_color_extrinsics"] = tf_info
    skipped = {k.split(":", 1)[1]: v for k, v in counts.items() if k.startswith("skipped_before_partner_stream:")}
    if skipped:
        summary["skipped_before_partner_stream"] = skipped
    if allow_late_calibration:
        summary["late_calibration_allowed"] = True
        summary["skipped_before_calibration"] = {k.split(":", 1)[1]: v for k, v in counts.items()
                                                 if k.startswith("skipped_before_calibration:")}
    (output/"export.json").write_text(json.dumps(summary, indent=2)+"\n")
    return summary


if __name__ == "__main__":
    cli = argparse.ArgumentParser(description=__doc__)
    cli.add_argument("source", type=Path)
    cli.add_argument("output", type=Path)
    cli.add_argument("--seconds", type=seconds_to_ns)
    cli.add_argument("--allow-late-calibration", action="store_true",
                     help="drop and count images recorded before the calibration messages (physical bags only)")
    cli.add_argument("--extrinsics-from-tf", action="store_true",
                     help="if no depth-to-colour Extrinsics topic was recorded, use the RealSense /tf_static chain")
    cli.add_argument("--topic-map", type=Path, help="JSON mapping canonical topic names to recorded topic names")
    cli.add_argument("--depth-every", type=int, help="sparse mode: write only every N-th depth image, no colour")
    cli.add_argument("--keep-from-ns", type=int, help="sparse mode: first kept camera stamp (depth warm-up trim)")
    args = cli.parse_args()
    topic_map = json.loads(args.topic_map.read_text()) if args.topic_map else None
    print(json.dumps(export(args.source, args.output, args.seconds, allow_late_calibration=args.allow_late_calibration,
                            extrinsics_from_tf=args.extrinsics_from_tf, topic_map=topic_map,
                            depth_every=args.depth_every, keep_from_ns=args.keep_from_ns),
                     indent=2))
