#!/usr/bin/env python3
"""Markdown comparison table from evaluate.py --json results.

  eval/compare.py RUN_A/planar.json RUN_B/planar.json [--title TITLE]

The system name is the name of the directory holding each JSON file.
"""

import argparse
import json
import math
import os


def row(name, r):
    a, p = r['ate'], r['rpe']
    floors = r.get('floors')
    floor_txt = (f"{100 * floors['accuracy']:.1f} % ({'-'.join(map(str, floors['sequence']))})"
                 if floors else 'n/a (single floor)')
    return (f"| {name} | {a['rmse']:.3f} | {a['max']:.3f} | {math.degrees(a['yaw_rmse']):.2f} | "
            f"{p['trans_percent']:.2f} | {floor_txt} | {a['pairs']} |")


def main():
    ap = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    ap.add_argument('results', nargs='+')
    ap.add_argument('--title', default='SLAM comparison')
    args = ap.parse_args()
    lines = [f'## {args.title}', '',
             '| system | ATE RMSE (m) | ATE max (m) | yaw RMSE (deg) | RPE (% of 1 m) | floor labels | poses |',
             '|---|---|---|---|---|---|---|']
    planar = None
    for path in args.results:
        with open(path) as f:
            r = json.load(f)
        planar = r.get('planar', planar)
        lines.append(row(os.path.basename(os.path.dirname(os.path.abspath(path))), r))
    lines += ['', 'ATE after 4-DoF alignment' + (', x-y-yaw only (planar)' if planar else '') + '.']
    print('\n'.join(lines))


if __name__ == '__main__':
    main()
