"""Check a prepared MTG Dataset store without changing any of its files."""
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


def check_sums(folder):
    """Verify a raw robot folder against its SHA256SUMS (reads every byte)."""
    bad = []
    for line in (folder/'SHA256SUMS').read_text().splitlines():
        if line.strip():
            want, name = line.split(maxsplit=1)
            if digest(folder/name.strip().lstrip('*')) != want:
                bad.append(f'{folder}/{name.strip()} checksum mismatch')
    return bad


def audit(root, catalogue, images=False):
    """raw_data and results for every recording; cleaned_data wherever a recording has prepared inputs."""
    problems = []
    count = cleaned = 0
    prepared_with = digest(root/'calibration/robots_prepare_96d5456.json')
    with (root/'calibration/camera/camera_intrinsics.csv').open() as f:
        cameras = {(r['recording'],r['robot']) for r in csv.DictReader(f)}
    with catalogue.open() as stream:
        rows = list(csv.DictReader(stream))
    for row in rows:
        rel = row['recording']
        raw, directory, results = root/'raw_data'/rel, root/'cleaned_data'/rel, root/'results'/rel
        robots = row['roster'].split()
        try:
            for robot in robots:
                folder = raw/robot
                if not (folder/'SHA256SUMS').is_file() or not list((folder/'sensors').glob('*.mcap')):
                    problems.append(f'{rel}/{robot} raw recording incomplete')
                elif images:
                    problems += check_sums(folder)
                if (rel,robot) not in cameras:
                    problems.append(f'{rel}/{robot} missing camera intrinsics')
                count += 1
            for path in [results/'truth/truth_floor.csv', results/'truth/gt_outages.json',
                         results/'fleet/admm/graph.json', results/'fleet/gbp/fleet.json']:
                if not path.is_file() or not path.stat().st_size:
                    problems.append(str(path))
            for method in ('admm', 'gbp', 'mesa', 'gtsam'):
                folder = results/'fleet'/method
                if not (folder/'fleet.json').is_file():
                    problems.append(f'{rel}/{method} missing fleet summary')
                if row[method+'_status'] in ('converged','unconverged'):
                    for robot in robots:
                        track = folder/robot/'trajectory.tum'
                        if not track.is_file() or not track.stat().st_size:
                            problems.append(str(track))
            if not directory.is_dir():
                continue
            cleaned += 1
            info = json.loads((directory/'prep_manifest.json').read_text())
            if info['registry_sha256'] != prepared_with:
                problems.append(rel + ' preparation registry mismatch')
            if sorted(info['robots']) != sorted(robots):
                problems.append(rel + ' roster mismatch')
            if abs(info['evaluation_window']['start_epoch'] - float(row['release_epoch_s'])) > 10:
                problems.append(rel + ' window mismatch')
            if 'PASS' not in (directory/'VERIFY.txt').read_text():
                problems.append(rel + ' verify report')
            for r in robots:
                inputs = directory/'inputs'/r
                for name in ['rgbd.tar', 'rgbd.tar.sha256', 'imu.npz', 'clock.json',
                             'scans.npz', 'odom_reint.tum', 'apriltags.jsonl',
                             'inputs.json', 'topic_map.json']:
                    path = inputs/name
                    if not path.is_file() or not path.stat().st_size:
                        problems.append(str(path))
                checksum = (inputs/'rgbd.tar.sha256').read_text().split()
                if not checksum or len(checksum[0]) != 64 or (images and digest(inputs/'rgbd.tar') != checksum[0]):
                    problems.append(f'{rel}/{r} RGB-D checksum mismatch')
        except (OSError, KeyError, ValueError) as exc:
            problems.append(f'{rel} {exc}')
    with (catalogue.parent/'communication.csv').open() as f:
        expected = list(csv.DictReader(f))
    with (root/'results/S6/s6_results.csv').open() as f:
        if list(csv.DictReader(f)) != expected:
            problems.append('S6 summary differs from the archived catalogue')
    for case in expected:
        job = root/'results/S6'/case['run']/case['mode']/(case['method']+'_'+case['profile'])
        if not job.is_dir():
            problems.append(str(job))
    print(f'{len(expected)} S6 replay locations checked')
    print(f'{len(rows)} recordings, {count} robot recordings, {cleaned} with prepared inputs, {len(problems)} issues')
    print('Raw and RGB-D checksums recomputed' if images else 'File presence and metadata only')
    for issue in problems:
        print(issue)
    return problems


if __name__ == '__main__':
    cli = argparse.ArgumentParser(description=__doc__)
    cli.add_argument('root', type=Path)
    cli.add_argument('--images', action='store_true', help='Also hash every raw recording and RGB-D archive (about 1 TB)')
    cli.add_argument('--catalogue', type=Path, default=Path(__file__).resolve().parent.parent/'catalogue/recordings.csv')
    args = cli.parse_args()
    try:
        errors = audit(args.root, args.catalogue, args.images)
    except (OSError, ValueError, KeyError) as exc:
        cli.error(f'Check store and catalogue paths: {exc}')
    raise SystemExit(int(bool(errors)))
