#!/usr/bin/env python3
"""stream_to_rosbag2.py <vio_dir> <bag_dir>: vio.cdrstream + topics.json -> rosbag2 (sqlite3) bag.

Runs INSIDE the ROS 2 Humble container (swarmslam.sif), which has rosbag2_py but no MCAP storage plugin. The CDR
bytes are copied verbatim (no decode/re-encode), so the bag carries exactly what vio_input.py wrote.
"""
import json
import struct
import sys
from pathlib import Path

import rosbag2_py

src, dst = Path(sys.argv[1]), Path(sys.argv[2])
topics = json.loads((src / "topics.json").read_text())
w = rosbag2_py.SequentialWriter()
w.open(rosbag2_py.StorageOptions(uri=str(dst), storage_id="sqlite3"),
       rosbag2_py.ConverterOptions(input_serialization_format="cdr", output_serialization_format="cdr"))
for t in topics:
    w.create_topic(rosbag2_py.TopicMetadata(name=t["name"], type=t["type"], serialization_format="cdr"))
n = 0
with open(src / "vio.cdrstream", "rb") as f:
    while True:
        h = f.read(13)
        if not h:
            break
        i, t_ns, ln = struct.unpack("<BqI", h)
        w.write(topics[i]["name"], f.read(ln), t_ns)
        n += 1
del w
print(f"wrote {n} messages to {dst}")
