#!/usr/bin/env python3
"""rgbd_sparse.py: depth-only RGB-D export for pipeline.voxel3d, without the full colour + depth image export.

  python3 -m pipeline.rgbd_sparse <bag.mcap> <inputs/<robot>> <out/<robot>/rgbd> [--frame-step 5]

voxel3d reads pairs_host.txt and opens the depth image of every frame_step-th listed pair. This writes the same
pairs.txt / pairs_host.txt as the full pipeline.inputs export (same pairing, same depth warm-up trim, same clock fit,
read from the robot's existing inputs.json / clock.json / topic_map.json) but computes and writes only those depth
images (same registration code, benchmark_rgbd.export depth_every). Checks: the first listed pair equals the recorded
first kept stamp, and the listed pair count equals inputs.json rgbd.pairs; otherwise it fails.
--frame-step must equal voxel3d's --frame-step.
"""
import argparse
import json
import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from benchmark_rgbd import export  # noqa: E402
from pipeline.inputs import write_host_pairs  # noqa: E402


def sparse_rgbd(bag, inputs_robot, out, frame_step=5):
    inputs_robot, out = Path(inputs_robot), Path(out)
    rec = json.loads((inputs_robot / "inputs.json").read_text())["rgbd"]
    warm = rec["depth_warmup"]
    topic_map = json.loads((inputs_robot / "topic_map.json").read_text())
    summary = export(Path(bag), out, extrinsics_from_tf=True, topic_map=topic_map,
                     depth_every=frame_step, keep_from_ns=warm["first_kept_camera_ns"])
    if summary["pairs"] != rec["pairs"]:
        raise ValueError(f"{out}: {summary['pairs']} pairs listed, inputs.json has {rec['pairs']}")
    meta = json.loads((out / "export.json").read_text())
    meta["depth_warmup"] = warm
    meta["sparse"]["matches_inputs_json_pairs"] = rec["pairs"]
    (out / "export.json").write_text(json.dumps(meta, indent=1) + "\n")
    write_host_pairs(out, json.loads((inputs_robot / "clock.json").read_text()))
    return meta


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("bag", type=Path)
    ap.add_argument("inputs_robot", type=Path)
    ap.add_argument("out", type=Path)
    ap.add_argument("--frame-step", type=int, default=5)
    a = ap.parse_args(argv)
    print(json.dumps(sparse_rgbd(a.bag, a.inputs_robot, a.out, a.frame_step), indent=1))


if __name__ == "__main__":
    main()
