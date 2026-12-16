#!/usr/bin/env python3
"""Mean and spread over repeated runs, from evaluate.py --json results.

  eval/aggregate_runs.py benchmark/seed_*/*/planar.json [--title TITLE] [--json OUT]

Each result sits in RUN_DIR/SYSTEM/planar.json (RUN_DIR is one repeat, e.g.
seed_3). Map results (map_quality.py --json) next to it, named map_*.json,
give the map score: mean F1 over the maps of that run (one per floor for
mfslam). For every system the table gives the mean and the sample standard
deviation over its runs, and the per-run table lists every run.
"""

import argparse
import glob
import json
import math
import os
import statistics
from collections import defaultdict

METRICS = [  # key, column title, format
    ('ate', 'ATE RMSE (m)', '{:.3f}'),
    ('ate_max', 'ATE max (m)', '{:.3f}'),
    ('yaw', 'yaw RMSE (deg)', '{:.2f}'),
    ('rpe', 'RPE (% of 1 m)', '{:.2f}'),
    ('floors', 'floor labels (%)', '{:.1f}'),
    ('map', 'map score (F1)', '{:.3f}'),
]


def load_run(path):
    """Metrics of one run (planar.json path) as a dict; missing ones are None."""
    with open(path) as f:
        r = json.load(f)
    a, p = r['ate'], r['rpe']
    floors = r.get('floors')
    f1 = []
    for m in sorted(glob.glob(os.path.join(os.path.dirname(os.path.abspath(path)), 'map_*.json'))):
        with open(m) as f:
            f1.append(json.load(f)['quality']['f1'])
    return {
        'ate': a['rmse'], 'ate_max': a['max'], 'yaw': math.degrees(a['yaw_rmse']), 'rpe': p['trans_percent'],
        'floors': 100 * floors['accuracy'] if floors else None,
        'floor_sequence': '-'.join(map(str, floors['sequence'])) if floors else None,
        'map': sum(f1) / len(f1) if f1 else None,
    }


def mean_sd(values, fmt):
    values = [v for v in values if v is not None]
    if not values:
        return 'n/a'
    if len(values) == 1:
        return fmt.format(values[0])
    return f'{fmt.format(statistics.mean(values))} ± {fmt.format(statistics.stdev(values))}'


def main():
    ap = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    ap.add_argument('results', nargs='+', help='RUN_DIR/SYSTEM/planar.json files')
    ap.add_argument('--title', default='Repeated runs')
    ap.add_argument('--json', help='write the per-run metrics and the summary here')
    args = ap.parse_args()

    runs = defaultdict(dict)  # system -> run name -> metrics
    for path in args.results:
        system_dir = os.path.dirname(os.path.abspath(path))
        runs[os.path.basename(system_dir)][os.path.basename(os.path.dirname(system_dir))] = load_run(path)

    lines = [f'## {args.title}', '',
             '| system | runs | ' + ' | '.join(t for _, t, _ in METRICS) + ' |',
             '|---|---|' + '---|' * len(METRICS)]
    summary = {}
    for system in sorted(runs):
        rs = list(runs[system].values())
        lines.append(f'| {system} | {len(rs)} | '
                     + ' | '.join(mean_sd([r[k] for r in rs], fmt) for k, _, fmt in METRICS) + ' |')
        summary[system] = {k: [r[k] for r in rs] for k, _, _ in METRICS}
    lines += ['', 'Mean ± sample standard deviation over the runs (one Gazebo seed each). ATE after 4-DoF '
              'alignment, x-y-yaw only. Map score: mean F1 of the run\'s maps against the true walls.', '',
              '### Every run', '',
              '| system | run | ' + ' | '.join(t for _, t, _ in METRICS) + ' | floor sequence |',
              '|---|---|' + '---|' * (len(METRICS) + 1)]
    for system in sorted(runs):
        for name in sorted(runs[system]):
            r = runs[system][name]
            cells = [fmt.format(r[k]) if r[k] is not None else 'n/a' for k, _, fmt in METRICS]
            lines.append(f'| {system} | {name} | ' + ' | '.join(cells) + f" | {r['floor_sequence'] or 'n/a'} |")
    print('\n'.join(lines))
    if args.json:
        with open(args.json, 'w') as f:
            json.dump({'runs': runs, 'summary': summary}, f, indent=1)


if __name__ == '__main__':
    main()
