#!/usr/bin/env python3
"""Convert the adapter's indexed CDR stream into a ROS 2 Humble sqlite bag."""
import json
import struct
import sys
from pathlib import Path

import rosbag2_py

source, destination = Path(sys.argv[1]), Path(sys.argv[2])
topics = json.loads((source / "topics.json").read_text())
writer = rosbag2_py.SequentialWriter()
writer.open(rosbag2_py.StorageOptions(uri=str(destination), storage_id="sqlite3"),
            rosbag2_py.ConverterOptions(input_serialization_format="cdr", output_serialization_format="cdr"))
for topic in topics:
    writer.create_topic(rosbag2_py.TopicMetadata(
        name=topic["name"], type=topic["type"], serialization_format="cdr"))
messages = 0
with (source / "messages.cdrstream").open("rb") as stream:
    while True:
        header = stream.read(13)
        if not header:
            break
        topic_index, timestamp_ns, size = struct.unpack("<BqI", header)
        payload = stream.read(size)
        if len(payload) != size:
            raise ValueError("truncated CDR message stream")
        writer.write(topics[topic_index]["name"], payload, timestamp_ns)
        messages += 1
del writer
print(f"wrote {messages} messages to {destination}")
