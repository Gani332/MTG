#!/usr/bin/env python3
"""extract_s4_truth.py <s4_package_dir> <out_dir>: adapt an S4 fleet package to make_real_truth.py's input layout.

S4 packages (e.g. ORKAR-S4-4robots-3dfca8cf339d) carry the authoritative fleet ground truth in source.mcap (recorded at
the supervisor, topics /optitrack/rigid_bodies/orkar_agvNNN) and the protocol in manifest.json (per-robot offset_deg,
record_release_epoch, scored_seconds). Read-only on the package. Writes:
  <robot>.npz                 "gt": rows (header_ns, record_ns, x, y, z, qx, qy, qz, qw), as extract_s1.py does
  supervisor_manifest.json    {"config": {"robots": [{"name", "forward_yaw_offset_deg"}]}}
  s4_timing_recheck.json      {"evaluation_window": {"start_epoch", "end_epoch"}}
  extract_s4.json             counts, header-vs-record lag and the source checksums used
Every GT message in source.mcap is decoded; a decode failure aborts (nothing is skipped silently).
"""
import argparse
import hashlib
import json
from pathlib import Path

import numpy as np
from mcap.reader import make_reader
from mcap_ros2.decoder import DecoderFactory

PREFIX = "/optitrack/rigid_bodies/orkar_"


def sha256(path):
    h = hashlib.sha256()
    with open(path, "rb") as f:
        for chunk in iter(lambda: f.read(1 << 20), b""):
            h.update(chunk)
    return h.hexdigest()


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("package", type=Path)
    ap.add_argument("out", type=Path)
    a = ap.parse_args()
    man = json.loads((a.package / "manifest.json").read_text())
    robots = sorted(man["routes"])
    offsets = man["offset_deg"]
    t0 = float(man["record_release_epoch"])
    t1 = t0 + float(man["scored_seconds"])
    a.out.mkdir(parents=True, exist_ok=True)

    rows = {r: [] for r in robots}
    with open(a.package / "source.mcap", "rb") as f:
        reader = make_reader(f, decoder_factories=[DecoderFactory()])
        for schema, channel, message, msg in reader.iter_decoded_messages(
                topics=[PREFIX + r for r in robots]):
            r = channel.topic[len(PREFIX):]
            st = msg.header.stamp.sec * 10**9 + msg.header.stamp.nanosec
            p, q = msg.pose.position, msg.pose.orientation
            rows[r].append((st, message.log_time, p.x, p.y, p.z, q.x, q.y, q.z, q.w))

    stats = {}
    for r in robots:
        g = np.asarray(rows[r], dtype=float)
        if not len(g):
            raise SystemExit(f"no ground truth for {r} in source.mcap")
        g = g[np.argsort(g[:, 0], kind="stable")]
        np.savez_compressed(a.out / f"{r}.npz", gt=g)
        t = g[:, 0] / 1e9
        w = (t >= t0) & (t <= t1)
        d = np.diff(g[w, 0]) / 1e9
        stats[r] = {"samples": int(len(g)), "in_window": int(w.sum()),
                    "window_covered": bool(t[w].min() <= t0 + 0.5 and t[w].max() >= t1 - 0.5) if w.any() else False,
                    "largest_gap_s": float(d.max()) if len(d) else None,
                    "record_minus_header_ms_median": float(np.median(g[:, 1] - g[:, 0]) / 1e6),
                    "non_increasing_header_stamps": int((np.diff(np.asarray(rows[r])[:, 0]) <= 0).sum())}
    (a.out / "supervisor_manifest.json").write_text(json.dumps(
        {"source": "S4 manifest.json", "protocol": man.get("protocol"),
         "config": {"robots": [{"name": r, "forward_yaw_offset_deg": float(offsets[r])} for r in robots]}}, indent=1))
    (a.out / "s4_timing_recheck.json").write_text(json.dumps(
        {"evaluation_window": {"start_epoch": t0, "end_epoch": t1}}, indent=1))
    (a.out / "extract_s4.json").write_text(json.dumps(
        {"package": a.package.name, "window_epoch_s": [t0, t1], "robots": stats,
         "sha256": {"source.mcap": sha256(a.package / "source.mcap"),
                    "manifest.json": sha256(a.package / "manifest.json")}}, indent=1))
    print(json.dumps(stats, indent=1))


if __name__ == "__main__":
    main()
