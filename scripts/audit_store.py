"""Check a prepared MTG-SLAM store without changing any of its files."""
import argparse
import csv
import hashlib
import json
from pathlib import Path


def digest(path):
    h = hashlib.sha256()
    with path.open('rb') as source:
        for block in iter(lambda: source.read(1024 * 1024), b''):
            h.update(block)
    return h.hexdigest()


def audit(root, catalogue, images=False):
    problems = []
    count = 0
    registry = digest(root/'calibration/robots.json')
    with catalogue.open() as stream:
        rows = list(csv.DictReader(stream))
    for row in rows:
        rel = row['recording']
        directory = root/'cleaned_data'/rel
        results = root/'results'/rel
        robots = row['roster'].split()
        try:
            info = json.loads((directory/'prep_manifest.json').read_text())
            if info['registry_sha256'] != registry:
                problems.append(rel + ' registry mismatch')
            if sorted(info['robots']) != sorted(robots):
                problems.append(rel + ' roster mismatch')
            if abs(info['evaluation_window']['start_epoch'] - float(row['release_epoch_s'])) > 10:
                problems.append(rel + ' window mismatch')
            if 'PASS' not in (directory/'VERIFY.txt').read_text():
                problems.append(rel + ' verify report')
            for path in [directory/'truth/truth_floor.csv', directory/'truth/gt_outages.json',
                         results/'fleet/admm/graph.json', results/'fleet/gbp/fleet.json']:
                if not path.is_file() or not path.stat().st_size:
                    problems.append(str(path))
            for r in robots:
                inputs = directory/'inputs'/r
                for name in ['rgbd.tar', 'rgbd.tar.sha256', 'imu.npz', 'clock.json',
                             'scans.npz', 'odom_reint.tum', 'apriltags.jsonl',
                             'inputs.json', 'topic_map.json']:
                    path = inputs/name
                    if not path.is_file() or not path.stat().st_size:
                        problems.append(str(path))
                if images and digest(inputs/'rgbd.tar') != (inputs/'rgbd.tar.sha256').read_text().split()[0]:
                    problems.append(f'{rel}/{r} RGB-D checksum mismatch')
                count += 1
        except (OSError, KeyError, ValueError) as exc:
            problems.append(f'{rel} {exc}')
    print(f'{len(rows)} recordings, {count} robot inputs checked, {len(problems)} issues')
    print('RGB-D hashes recomputed' if images else 'File presence and metadata only')
    for issue in problems:
        print(issue)
    return problems


if __name__ == '__main__':
    cli = argparse.ArgumentParser(description=__doc__)
    cli.add_argument('root', type=Path)
    cli.add_argument('--images', action='store_true', help='Also hash every RGB-D archive (hundreds of GB)')
    cli.add_argument('--catalogue', type=Path, default=Path(__file__).resolve().parent.parent/'catalogue/recordings.csv')
    args = cli.parse_args()
    raise SystemExit(int(bool(audit(args.root, args.catalogue, args.images))))
