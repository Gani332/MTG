"""Match Motive exports by camera geometry, keeping date-only assignments separate."""
import argparse
import csv
import datetime as dt
import hashlib
import itertools
import json
import math
import sys
import xml.etree.ElementTree as ET
from pathlib import Path

BASE = Path(__file__).resolve().parents[1]


def read_profile(path):
    xml = ET.parse(path)
    keys = ('Year','Month','Day','Hour','Minute','Second')
    time = dt.datetime(*(int(xml.find('.//Date').get(k)) for k in keys))
    residual = xml.find('.//TriangulationMeanResidual')
    values = [1000*float(residual.get(k)) for k in ('Error','Error50Percentile','Error95Percentile','Error99Percentile')]
    cameras = {cam.get('Serial').lstrip('M'): tuple(float(cam.find('Extrinsic').get(k)) for k in 'XYZ')
               for cam in xml.findall('.//Camera')}
    if len(cameras) != int(xml.find('.//Cameras').get('Count')):
        raise ValueError('Missing or duplicate cameras')
    return time, cameras, values, hashlib.sha256(path.read_bytes()).hexdigest()


def match(cameras, observed):
    if cameras.keys() != observed.keys() or len(cameras) < 3:
        return False
    # A floor-origin change preserves distances between cameras.
    return all(abs(math.dist(cameras[a], cameras[b])-math.dist(observed[a], observed[b])) < 1e-5
               for a,b in itertools.combinations(cameras, 2))


def main():
    cli = argparse.ArgumentParser(description=__doc__)
    cli.add_argument('data', type=Path, help='acquisition folders containing run_id/mocap_state.json')
    cli.add_argument('profile', nargs='+', type=Path)
    args = cli.parse_args()
    profiles = sorted(read_profile(p) for p in args.profile)
    out = csv.writer(sys.stdout)
    out.writerow(['recording_id','profile_date','basis','cameras','mean_mm','p50_mm','p95_mm','p99_mm','sha256'])
    for row in csv.DictReader((BASE/'catalogue/recordings.csv').open()):
        when = dt.datetime.fromtimestamp(float(row['release_epoch_s']),dt.timezone.utc).replace(tzinfo=None)
        prior = [p for p in profiles if p[0] <= when]
        states = list(args.data.glob('*/'+row['run_id']+'/mocap_state.json'))
        basis = 'chronology only'
        if states:
            if len(states) != 1:
                raise ValueError('Ambiguous snapshot')
            state = json.loads(states[0].read_text())
            observed = {c['name'].split('#')[-1]: c['position'] for c in state['camera_calibration']['cameras']}
            prior = [p for p in prior if match(p[1],observed)]
            basis = 'camera geometry'
        if not prior:
            raise ValueError('No applicable profile for '+row['recording_id'])
        t, cams, values, sha = prior[-1]
        out.writerow([row['recording_id'], t.date(), basis, len(cams), *[round(x,6) for x in values], sha])


if __name__ == '__main__':
    main()
