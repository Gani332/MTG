"""Diagnostic tag-face check for one recording (Section 2.3). Not used for any reported result.

Each robot carries the same AprilTag identifier on all four faces of its box, so a heading
measurement between robots is only known up to a multiple of 90 degrees. For every
sighting_heading factor in the recording's GTSAM graph, this script uses OptiTrack to pick the
face (z + k*90 deg) closest to the true relative heading, then writes the original and the
face-corrected graph. Solve both with publication/gtsam_replay.py and score them at the
graph keyframes.

usage: python3 face_check.py <store>/results/<recording> <registry robots.json> <out_dir>
"""
import copy
import json
import math
import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[2] / 'publication'))
from pipeline import evaluate, link_check as L  # noqa: E402

TOLERANCE_NS = 200_000_000


def main(result_dir, registry, out_dir):
    result_dir, out_dir = Path(result_dir), Path(out_dir)
    robots = json.loads(Path(registry).read_text())['robots']
    graph_path = json.loads((result_dir / 'fleet/gtsam/fleet.json').read_text())['solver']['graph']
    graph = json.loads(Path(graph_path).read_text())
    truth_dir = result_dir / 'truth'
    stamps = {tuple(v['id']): v.get('t_ns') for v in graph['variables'] if isinstance(v['id'], list)}
    truth = {}
    for robot in graph['robots']:
        try:
            truth[robot] = L.truth_sensor(truth_dir, robot, evaluate.reference_arms(robots, robot, truth_dir)[graph['frame'][robot]])
        except SystemExit:
            truth[robot] = None
    fixed = copy.deepcopy(graph)
    scored = changed = 0
    for factor in fixed['factors']:
        if factor['kind'] != 'sighting_heading':
            continue
        (a, ka), (b, kb) = factor['vars']
        if truth.get(a) is None or truth.get(b) is None:
            continue
        pa = L.pose_at(truth[a], stamps[(a, ka)], TOLERANCE_NS)
        pb = L.pose_at(truth[b], stamps[(b, kb)], TOLERANCE_NS)
        if pa is None or pb is None:
            continue
        scored += 1
        true_rel, z = L.rel(pa, pb)[2], factor['z'][0]
        k = min(range(4), key=lambda k: abs(L.wrap(z + k * math.pi / 2 - true_rel)))
        if k:
            factor['z'] = [L.wrap(z + k * math.pi / 2)]
            changed += 1
    out_dir.mkdir(parents=True, exist_ok=True)
    (out_dir / 'graph_original.json').write_text(json.dumps(graph))
    (out_dir / 'graph_face_corrected.json').write_text(json.dumps(fixed))
    total = sum(f['kind'] == 'sighting_heading' for f in graph['factors'])
    print(json.dumps({'heading_measurements': total, 'with_reference': scored, 'faces_changed': changed}))


if __name__ == '__main__':
    if len(sys.argv) != 4:
        sys.exit(__doc__)
    main(*sys.argv[1:])
