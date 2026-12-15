#!/usr/bin/env python3
"""Floor identification of a kidnapped robot: distinct vs identical floors.

  eval/floor_id_benchmark.py [--build build] [--out floor_id] [--seeds 1 2 3]

Runs mfslam_floor_id_sim (see core/tools/floor_id_sim.cpp) on the building
with furniture that differs per floor and on the building with identical
floors, for every seed, and writes OUT/comparison.md with the share of
answers that were right, wrong or unsure, and confidently wrong (a wrong floor
with probability > 0.9), per method.
"""

import argparse
import csv
import json
import os
import subprocess

METHODS = [
    ('scan', 'Single-scan place recognition'),
    ('appearance', 'Appearance over time (no height)'),
    ('height', 'Lift height changes only (no scans)'),
    ('combined', 'Appearance + height changes (mfslam)'),
]


def main():
    ap = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    ap.add_argument('--build', default='build')
    ap.add_argument('--out', default='floor_id')
    ap.add_argument('--seeds', type=int, nargs='+', default=[1, 2, 3])
    args = ap.parse_args()
    tool = os.path.join(args.build, 'mfslam_floor_id_sim')
    res = {}
    for kind in ('distinct', 'identical'):
        res[kind] = []
        for seed in args.seeds:
            d = os.path.join(args.out, f'{kind}_seed{seed}')
            cmd = [tool, d, str(seed)] + (['--identical'] if kind == 'identical' else [])
            subprocess.run(cmd, check=True)
            with open(os.path.join(d, 'floor_id.json')) as f:
                r = json.load(f)['methods']
            # Once the lift rides alone pin the floor down (the height method's
            # first answer), every method could know: its share right from then on.
            with open(os.path.join(d, 'floor_id.csv')) as f:
                rows = list(csv.DictReader(f))
            t0 = next((float(x['t']) for x in rows if x['height'] != '-1'), None)
            after = [x for x in rows if t0 is not None and float(x['t']) >= t0]
            for key, _ in METHODS:
                r[key]['right_once_decidable'] = (sum(x[key] == x['true_floor'] for x in after) / len(after)
                                                  if after else float('nan'))
            res[kind].append(r)
    with open(os.path.join(args.out, 'results.json'), 'w') as f:
        json.dump(res, f, indent=1)

    n = len(args.seeds)
    lines = [f'## Which floor? Kidnapped robot in a mapped 3-floor building, {n} seeds', '',
             '| method | floors | right | wrong | unsure | confidently wrong | right once decidable |',
             '|---|---|---|---|---|---|---|']
    for key, label in METHODS:
        for kind in ('distinct', 'identical'):
            v = {m: 100 * sum(r[key][m] for r in res[kind]) / n
                 for m in ('right', 'wrong', 'unsure', 'confidently_wrong', 'right_once_decidable')}
            lines.append(f'| {label} | {kind} | {v["right"]:.1f} % | {v["wrong"]:.1f} % | {v["unsure"]:.1f} % '
                         f'| {v["confidently_wrong"]:.1f} % | {v["right_once_decidable"]:.1f} % |')
    lines += ['', 'Shares of the answers over the localisation tour (floors 1 -> 2 -> 0 by lift, start floor not '
              'given), means over seeds. An answer is the most likely floor when it leads the next one by 0.05 in '
              'probability; "confidently wrong" is a wrong floor with probability > 0.9. "Right once decidable": '
              'share right after the lift rides alone determine the floor (the second ride, about 240 s into the '
              '300 s tour); before that, on identical floors, no method can know.']
    text = '\n'.join(lines)
    with open(os.path.join(args.out, 'comparison.md'), 'w') as f:
        f.write(text + '\n')
    print(text)


if __name__ == '__main__':
    main()
