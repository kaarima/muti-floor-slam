#!/usr/bin/env python3
"""Markdown comparison table from evaluate.py --json results.

  eval/compare.py RUN_A/planar.json RUN_B/planar.json [--title TITLE]

The system name is the name of the directory holding each JSON file. Map
quality results (map_quality.py --json) next to it, named map_*.json, give
the map score column: mean F1 over the maps (one per floor for mfslam), and
the worst one.
"""

import argparse
import glob
import json
import math
import os


def map_score(result_path):
    """'mean (min)' F1 of the map_*.json files next to result_path, or 'n/a'."""
    f1 = []
    for path in sorted(glob.glob(os.path.join(os.path.dirname(os.path.abspath(result_path)), 'map_*.json'))):
        with open(path) as f:
            f1.append(json.load(f)['quality']['f1'])
    if not f1:
        return 'n/a'
    return f'{sum(f1) / len(f1):.3f}' + (f' (min {min(f1):.3f})' if len(f1) > 1 else '')


def row(name, r, map_txt='n/a'):
    a, p = r['ate'], r['rpe']
    floors = r.get('floors')
    floor_txt = (f"{100 * floors['accuracy']:.1f} % ({'-'.join(map(str, floors['sequence']))})"
                 if floors else 'n/a (single floor)')
    return (f"| {name} | {a['rmse']:.3f} | {a['max']:.3f} | {math.degrees(a['yaw_rmse']):.2f} | "
            f"{p['trans_percent']:.2f} | {floor_txt} | {map_txt} | {a['pairs']} |")


def main():
    ap = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    ap.add_argument('results', nargs='+')
    ap.add_argument('--title', default='SLAM comparison')
    args = ap.parse_args()
    lines = [f'## {args.title}', '',
             '| system | ATE RMSE (m) | ATE max (m) | yaw RMSE (deg) | RPE (% of 1 m) | floor labels | map score (F1) '
             '| poses |',
             '|---|---|---|---|---|---|---|---|']
    planar = None
    for path in args.results:
        with open(path) as f:
            r = json.load(f)
        planar = r.get('planar', planar)
        lines.append(row(os.path.basename(os.path.dirname(os.path.abspath(path))), r, map_score(path)))
    lines += ['', 'ATE after 4-DoF alignment' + (', x-y-yaw only (planar)' if planar else '') + '. '
              'Map score: F1 of map precision and recall against the true walls (eval/map_quality.py).']
    print('\n'.join(lines))


if __name__ == '__main__':
    main()
