"""Estimator adapters. Each module defines:

  NAME      registry name used in run configs
  INPUTS    input kinds it consumes (odom, rgbd, imu, scan, ...)
  RUNTIME   "local" (this machine) or "container" (Singularity image; see adapters/openvins.py for SCR, MTG_SIF, MTG_BINDS)
  run(robot_dir, robot, out, cfg) -> dict   writes out/trajectory.tum + out/trajectory.json (pipeline.tum)

Adding an algorithm = adding one module here and listing it in a run config.
"""
import importlib
from pathlib import Path

from mcap.reader import SeekingReader


def robot_bag(robot_dir: Path) -> Path:
    root = Path(robot_dir)
    preferred = sorted(set(root.glob("sensors/*_0.mcap")) | set(root.glob("*_sensors/*_0.mcap")))
    if not preferred:
        preferred = sorted(root.glob("*.mcap"))
    bags = preferred
    if not bags:
        raise FileNotFoundError(f"no sensors MCAP under {robot_dir}")
    if len(bags) > 1:
        raise ValueError(f"multiple sensor MCAPs under {robot_dir}; select or merge the intended input explicitly: {bags}")
    return bags[0]


def resolve_topics(bag: Path, canonical_topics, required=()):
    with Path(bag).open("rb") as stream:
        reader = SeekingReader(stream, record_size_limit=64 * 1024**2)
        if reader.get_header().profile != "ros2":
            raise ValueError(f"expected a ROS 2 MCAP: {bag}")
        summary = reader.get_summary()
    if summary is None or summary.statistics is None:
        raise ValueError(f"expected a finalized MCAP with topic statistics: {bag}")
    populated = {channel.topic for channel in summary.channels.values()
                 if summary.statistics.channel_message_counts.get(channel.id, 0)}
    result = {}
    required = set(required)
    for canonical in canonical_topics:
        matches = [topic for topic in populated if topic.endswith(canonical)]
        if canonical in populated:
            matches = [canonical]
        if len(matches) > 1:
            raise ValueError(f"ambiguous topic {canonical}: {sorted(matches)}")
        if matches:
            result[canonical] = matches[0]
        elif canonical in required:
            raise ValueError(f"required topic {canonical} not found in {bag}")
    return result


REMOVED = {"wheel_odom": "it duplicated wheel_odom_reint (both read odom_reint.tum); list wheel_odom_reint instead"}


def load(name: str):
    if name in REMOVED:
        raise ValueError(f"adapter {name} was removed: {REMOVED[name]}")
    mod = importlib.import_module(f"pipeline.adapters.{name}")
    for attr in ("NAME", "INPUTS", "RUNTIME", "run"):
        if not hasattr(mod, attr):
            raise TypeError(f"adapter {name} lacks {attr}")
    return mod
