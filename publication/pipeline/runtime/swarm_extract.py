#!/usr/bin/env python3
"""swarm_extract.py <run_dir> <out.json> <n_agents>: N-agent copy of runtime/swarmslam/extract_swarm_run.py (pull one
Swarm-SLAM arm's estimator outputs into one JSON); only the fixed two-agent loops are generalised.

Runs inside swarmslam.sif on the compute host (needs rclpy/rosbag2_py and cslam_common_interfaces). Reads no
reference data. The scoring against the synthetic reference happens elsewhere (score_swarm_s2b.py).

Collects, per agent: the final optimised graph seen by that agent's pose-graph manager (VERTEX_SE3 poses keyed by
(robot, index)), its keyframe timestamps, its log.csv counters, the keyframe_odom stream, and every
/cslam/inter_robot_loop_closure message (accepted and rejected) with its record time.
"""
import csv
import glob
import json
import os
import sys

ROBOT_LABEL_SHIFT = 48          # gtsam LabeledSymbol: (char << 56) | (label << 48) | index; label 'A' + robot id
INDEX_MASK = (1 << 48) - 1


def split_key(key):
    key = int(key)
    return ((key >> ROBOT_LABEL_SHIFT) & 0xFF) - ord("A"), key & INDEX_MASK


def last_snapshot(run, rid):
    snaps = sorted(glob.glob(f"{run}/cslam_logs/r{rid}/*/*/"))
    return snaps[-1] if snaps else None


def read_graph(path):
    vertices, edges = {}, []
    with open(path) as f:
        for line in f:
            p = line.split()
            if p[0].startswith("VERTEX_SE3"):
                r, i = split_key(p[1])
                vertices[f"{r}:{i}"] = [float(v) for v in p[2:9]]        # x y z qx qy qz qw
            elif p[0].startswith("EDGE_SE3"):
                (ra, ia), (rb, ib) = split_key(p[1]), split_key(p[2])
                edges.append({"a": [ra, ia], "b": [rb, ib], "rel": [float(v) for v in p[3:10]]})
    return vertices, edges


def read_stamps(path):
    out = {}
    with open(path) as f:
        for row in csv.DictReader(f):
            r, i = split_key(row["vertice_id"])
            out[f"{r}:{i}"] = int(row["sec"]) * 10**9 + int(row["nanosec"])
    return out


def read_log(path):
    out = {}
    with open(path) as f:
        for row in csv.reader(f):
            if len(row) == 2 and row[0] != "error":
                try:
                    out[row[0]] = float(row[1])
                except ValueError:
                    out[row[0]] = row[1]
    return out


def read_bags(run):
    import rosbag2_py
    from rclpy.serialization import deserialize_message
    from rosidl_runtime_py.utilities import get_message
    loops, keyframes = [], {}
    for bag in sorted(glob.glob(f"{run}/bags/*/")):
        r = rosbag2_py.SequentialReader()
        r.open(rosbag2_py.StorageOptions(uri=bag, storage_id="sqlite3"), rosbag2_py.ConverterOptions("", ""))
        types = {t.name: t.type for t in r.get_all_topics_and_types()}
        while r.has_next():
            topic, data, t_rec = r.read_next()
            if topic == "/cslam/inter_robot_loop_closure":
                m = deserialize_message(data, get_message(types[topic]))
                t = m.transform
                loops.append({"bag": os.path.basename(bag.rstrip("/")), "record_ns": t_rec, "success": bool(m.success),
                              "robot0": [m.robot0_id, m.robot0_keyframe_id], "robot1": [m.robot1_id, m.robot1_keyframe_id],
                              "t": [t.translation.x, t.translation.y, t.translation.z],
                              "q": [t.rotation.x, t.rotation.y, t.rotation.z, t.rotation.w]})
            elif topic.endswith("/cslam/keyframe_odom"):
                rid = int(topic.split("/")[1][1:])
                m = deserialize_message(data, get_message(types[topic]))
                keyframes.setdefault(rid, []).append({"id": m.id, "record_ns": t_rec,
                                       "stamp_ns": m.odom.header.stamp.sec * 10**9 + m.odom.header.stamp.nanosec})
    return loops, keyframes


def main():
    run, out, n = sys.argv[1], sys.argv[2], int(sys.argv[3])
    env = dict(line.strip().split("=", 1) for line in open(f"{run}/run.env") if "=" in line)
    result = {"run": os.path.basename(run.rstrip("/")), "run_env": env, "agents": {}}
    for name in glob.glob(f"{run}/sharing-*-input.json"):
        result.setdefault("publisher_receipts", {})[os.path.basename(name)] = json.load(open(name))
    for rid in range(n):
        snap = last_snapshot(run, rid)
        agent = {"snapshot": snap and os.path.relpath(snap, run)}
        if snap:
            g = os.path.join(snap, "optimized_global_pose_graph.g2o")
            if os.path.exists(g):
                agent["vertices"], agent["edges"] = read_graph(g)
            ts = os.path.join(snap, f"pose_timestamps{rid}.csv")
            if os.path.exists(ts):
                agent["keyframe_stamps"] = read_stamps(ts)
            agent["log"] = read_log(os.path.join(snap, "log.csv"))
        result["agents"][str(rid)] = agent
    result["loop_closures"], kf = read_bags(run)
    for rid in range(n):
        result["agents"][str(rid)]["keyframe_odom"] = kf.get(rid, [])
    json.dump(result, open(out, "w"))
    a = result["agents"]
    print(f"{result['run']}: graphs {[len(a[k].get('vertices', {})) for k in a]} vertices, "
          f"loop messages {len(result['loop_closures'])} ({sum(l['success'] for l in result['loop_closures'])} accepted)")


if __name__ == "__main__":
    main()
