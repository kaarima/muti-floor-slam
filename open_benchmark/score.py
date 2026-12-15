#!/usr/bin/env python3
"""Scores one system's run on one benchmark sequence.

  open_benchmark/score.py SEQUENCE_DIR ESTIMATE.tum [--floors FLOORS.csv]
                          [--map K=floor_K.yaml ...] [--planar] [--json OUT.json]

SEQUENCE_DIR   a sequence from make_dataset.sh (ground truth and true walls)
ESTIMATE.tum   your poses, TUM format (t x y z qx qy qz qw), in your map frame
--floors       your floor changes, "t floor" per line (start + every change);
               floor ids as you number them, mapped to the true floors in
               order of first visit
--map K=YAML   your map of true floor K (map_server YAML + PGM), repeatable.
               Without --map the map is drawn from the scans at your poses
               (needs build/mfslam_build_map) and scored against the walls of
               all floors: what a floor-unaware 2D system would draw.
--planar       x, y, yaw only (for 2D systems without z)

Prints the trajectory error (ATE / RPE after a 4-DoF alignment), floor label
accuracy and the map score (F1 against the true walls, 0.1 m tolerance).
"""

import argparse
import json
import os
import subprocess
import sys
import tempfile

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
EVAL = os.path.join(ROOT, 'eval')


def renumber_floors(path, out):
    """Maps the system's floor ids to 0, 1, 2... in order of first visit, the
    order of the tour's floors (0 -> 1 -> 2 -> 0)."""
    order = {}
    with open(path) as f, open(out, 'w') as g:
        for line in f:
            p = line.split()
            if len(p) < 2 or line.startswith('#'):
                continue
            k = int(float(p[1]))
            order.setdefault(k, len(order))
            g.write(f'{p[0]} {order[k]}\n')


def main():
    ap = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    ap.add_argument('sequence')
    ap.add_argument('estimate')
    ap.add_argument('--floors')
    ap.add_argument('--map', action='append', default=[], metavar='K=YAML')
    ap.add_argument('--planar', action='store_true')
    ap.add_argument('--json')
    ap.add_argument('--build', default=os.path.join(ROOT, 'build'))
    args = ap.parse_args()
    seq = args.sequence
    gt = os.path.join(seq, 'ground_truth.tum')
    walls = sorted(f for f in os.listdir(os.path.join(seq, 'walls')) if f.endswith('.txt'))
    tmp = tempfile.mkdtemp()
    result = {}

    cmd = [sys.executable, os.path.join(EVAL, 'evaluate.py'), args.estimate, gt, '--json', f'{tmp}/traj.json']
    if args.planar:
        cmd.append('--planar')
    if args.floors:
        renumber_floors(args.floors, f'{tmp}/floors.csv')
        cmd += ['--floors', f'{tmp}/floors.csv', '--num-floors', str(len(walls))]
    subprocess.run(cmd, check=False)
    with open(f'{tmp}/traj.json') as f:
        result['trajectory'] = json.load(f)

    align = ['--estimate', args.estimate, '--ground-truth', gt, '--json', f'{tmp}/map.json']
    maps = []
    if args.map:
        for m in args.map:
            k, path = m.split('=', 1)
            maps.append((f'floor {k}', path, [os.path.join(seq, 'walls', f'floor_{k}.txt')]))
    else:
        tool = os.path.join(args.build, 'mfslam_build_map')
        if not os.path.exists(tool):
            sys.exit(f'{tool} missing: build core, or pass --map')
        subprocess.run([tool, os.path.join(seq, 'scans.txt'), args.estimate, f'{tmp}/map.yaml'], check=True)
        maps.append(('all floors (one map)', f'{tmp}/map.yaml', [os.path.join(seq, 'walls', w) for w in walls]))
    result['maps'] = {}
    for name, path, w in maps:
        cmd = [sys.executable, os.path.join(EVAL, 'map_quality.py'), path] + align
        for x in w:
            cmd += ['--walls', x]
        subprocess.run(cmd, check=False, stdout=subprocess.DEVNULL)
        with open(f'{tmp}/map.json') as f:
            q = json.load(f)['quality']
        result['maps'][name] = q
        print(f'map score, {name}: F1 {q["f1"]:.3f} (precision {q["precision"]:.3f}, recall {q["recall"]:.3f})')
    if args.json:
        with open(args.json, 'w') as f:
            json.dump(result, f, indent=1)


if __name__ == '__main__':
    main()
