#!/usr/bin/env python3
"""MTG Dataset | Browse recordings, score trajectories and replay frozen graphs."""
import argparse
import csv
import gzip
import json
import os
from pathlib import Path
import subprocess
import sys
import tempfile

ROOT = Path(__file__).resolve().parent
PUB = ROOT / 'publication'
sys.path.insert(0, str(PUB))
from score import score


def catalogue():
    with (ROOT/'catalogue/recordings.csv').open() as f:
        return {row['recording_id']: row for row in csv.DictReader(f)}


def demo():
    """Re-align matched S1 positions using one rigid transform for all robots."""
    with gzip.open(ROOT/'examples/S1-08-01.csv.gz', 'rt') as f:
        data = [dict(robot=r['robot'], t_ns=round(float(r['elapsed_s'])*1e9),
                     gt_xy=[float(r['optitrack_'+a+'_m']) for a in 'xy'],
                     est_xy=[float(r['admm_'+a+'_m']) for a in 'xy'])
                for r in csv.DictReader(f)]
    result = score(data)
    value = result['planar_ate_rmse_m'] * 100
    print(f"S1-08-01 | ADMM | {result['represented_robots']} robots | "
          f"{len(data):,} matched positions | shared ATE {value:.5f} cm")
    if len(data) != 37431 or result['represented_robots'] != 8 or abs(value-6.08662) > 1e-5:
        raise SystemExit('Score does not reproduce the packaged reference.')
    return value


def example():
    """Solve an eight-robot measurement graph and check the final objective."""
    with tempfile.TemporaryDirectory() as tmp:
        src, dst = Path(tmp)/'graph.json', Path(tmp)/'solution.json'
        with gzip.open(ROOT/'examples/S1-08-01.graph.json.gz') as f:
            src.write_bytes(f.read())
        subprocess.run([sys.executable, str(PUB/'gtsam_replay.py'), str(src), str(dst)], check=True)
        result = json.loads(dst.read_text())
        meta = result['metadata']
        if (meta['sha256'] != '93e1fb835707fec128db1b59c5a167434af2f07c0d69388d03859e76c3946346'
                or meta['hit_limit'] or meta['derivative_check'] > 1e-7
                or len(result['variables']) != 2569 or abs(meta['error_after'] - 3198.105659) > .001):
            raise SystemExit('S1 graph solution did not reproduce the reference.')
        print('Verified S1-08-01 | 2,569 variables | 5,005 factors')


def solve(args, run):
    graph = run/'fleet/admm/graph.json'
    if not graph.is_file():
        raise SystemExit(f'Missing frozen graph: {graph}')
    dest = args.out.resolve()
    if dest.is_relative_to(args.results.resolve()):
        raise SystemExit('Choose an output outside the results archive.')
    dest.parent.mkdir(parents=True, exist_ok=True)
    if dest.exists():
        raise SystemExit(f'Refusing to overwrite {dest}')
    if args.method == 'gtsam':
        subprocess.run([sys.executable, str(PUB/'gtsam_replay.py'), str(graph), str(dest)], check=True)
    else:
        from distributed import replay
        replay(graph, args.method, dest, args.profile, args.recording)


def rescore(args, row, run):
    fleet = run/'fleet'/args.method
    robots = row['roster'].split()
    status = row[args.method+'_status']
    if status.startswith('diverged') or status == 'no full-team score':
        raise SystemExit(f"{args.recording} {args.method}: {status}. No reportable team ATE.")
    if not (fleet/'fleet.json').is_file():
        raise SystemExit(f"Missing {fleet}/fleet.json. Set MTG_RESULTS to the directory containing S1, S2, …")
    from pipeline import evaluate
    groups = json.loads((fleet/'fleet.json').read_text())['shared_frame_groups']
    if len(groups) != 1 or sorted(groups[0]) != sorted(robots):
        raise SystemExit('No single map for this team. Shared ATE is undefined.')
    if args.out.resolve().is_relative_to(args.results.resolve()):
        raise SystemExit('Choose an output outside the results archive.')
    if args.out.exists():
        raise SystemExit(f'Refusing to overwrite {args.out}')
    args.out.mkdir(exist_ok=False, parents=True)
    result = evaluate.team([fleet/r for r in robots], run/'truth', PUB/'pipeline/robots.json', args.out)
    print(json.dumps(result['team_score'], indent=2))
    print('Published status:', row[args.method+'_status'])


def main():
    cli = argparse.ArgumentParser(description=__doc__)
    commands = cli.add_subparsers(dest='command',required=True)
    commands.add_parser('demo', help='Reproduce S1 shared ATE with standard Python')
    commands.add_parser('example', help='Run GTSAM on the packaged S1 graph')
    commands.add_parser('list', help='List the 25 paper recordings')
    commands.add_parser('show', help='Show roster, paths and reported scores').add_argument('recording')
    for command in ('solve','rescore'):
        p = commands.add_parser(command, help='Optimise a graph' if command=='solve' else 'Re-score archived estimates')
        p.add_argument('recording')
        p.add_argument('method', choices=['gbp','admm','mesa']+(['gtsam'] if command=='solve' else []))
        p.add_argument('--results', type=Path, default=os.environ.get('MTG_RESULTS','results'),
                       help='Results directory with S1, S2, ... subdirectories')
        p.add_argument('--out',type=Path,required=True,help='New solution JSON for solve, new directory for rescore')
        if command=='solve':
            p.add_argument('--profile', choices=['C0','C1','C2','C3','C4'], help='S6 batch profile on an S4-10 recording')
    args = cli.parse_args()
    if args.command=='demo':
        demo()
        return
    if args.command=='example':
        example()
        return
    rows = catalogue()
    if args.command=='list':
        for name,row in rows.items():
            print(f"{name:10s} {row['robots']:>2} robots  {row['duration_s']} s  {row['recording']}")
        return
    if args.recording not in rows:
        cli.error('Unknown recording. Run python3 mtg.py list')
    row = rows[args.recording]
    if args.command=='show':
        print(json.dumps(row, indent=2))
        return
    if args.command=='solve' and args.profile and (args.method=='gtsam' or not args.recording.startswith('S4-10-')):
        cli.error('S6 requires a distributed method on a ten-robot S4 graph.')
    run = args.results/row['recording']
    if args.command=='solve':
        solve(args, run)
    else:
        rescore(args, row, run)


if __name__ == '__main__':
    main()
