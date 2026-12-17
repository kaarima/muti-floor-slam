#!/usr/bin/env python3
"""How much barometer noise and drift mfslam's floor tracking takes.

  eval/baro_sweep.py [--build build] [--out baro_sweep] [--seeds 1 2 3 4 5] [--stairs]
                     [--noise 0.05 0.15 0.3 0.45 0.6] [--drift 0 2 8 20 50] [--fixed-windows]

Runs mfslam on the core simulator's tour with the barometer's white noise
changed (drift kept at the default 2 m/h) and then its drift changed (noise
kept at the default 0.15 m). For every setting and seed: floor-label accuracy
(online), whether the visited floor sequence is right, planar ATE, the number
of keyframes (no keyframes are made while the tracker thinks the robot is
between floors) and the processing time per scan. Writes OUT/results.json and
OUT/sweep.md. --fixed-windows turns off the floor tracker's noise-adaptive
slope windows (the tracker as it was before them), for comparison.

1 hPa of pressure is about 8 m of height; a fast weather change is 1-2 hPa per
hour, so 8-16 m/h. A consumer barometer has 0.05-0.1 m of noise at 20 Hz
after its own filtering; 0.3 m and above is a cheap or unfiltered sensor.
"""

import argparse
import json
import os
import sys

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
from sim_benchmark import evaluate, median, run  # noqa: E402

LIFT_SEQUENCE = [0, 1, 2, 0]
STAIRS_SEQUENCE = [0, 1, 2, 3, 1, 0]


def read_timing(d):
    out = {}
    with open(os.path.join(d, 'timing.txt')) as f:
        for line in f:
            k, v = line.split()
            out[k] = float(v)
    return out


def keyframes(d):
    with open(os.path.join(d, 'keyframes.tum')) as f:
        return sum(1 for line in f if line.strip() and not line.startswith('#'))


def one(build, out, seed, noise, drift, stairs, fixed=False):
    d = os.path.join(out, f'n{noise}_d{drift}_seed{seed}')
    cmd = [os.path.join(build, 'mfslam_run_sim'), d, str(seed), '--baro-noise', str(noise), '--baro-drift', str(drift)]
    if stairs:
        cmd.append('--stairs')
    if fixed:
        cmd.append('--fixed-windows')
    run(cmd)
    res = evaluate(d, floors=True)
    expected = STAIRS_SEQUENCE if stairs else LIFT_SEQUENCE
    return {'floor_accuracy': res['floors']['accuracy'], 'sequence': res['floors']['sequence'],
            'sequence_right': res['floors']['sequence'] == expected, 'ate_xy': res['ate']['rmse_xy'],
            'keyframes': keyframes(d), 'timing': read_timing(d)}


def row(label, rs):
    acc = [r['floor_accuracy'] for r in rs]
    return (f'| {label} | {100 * median(acc):.1f} % | {100 * min(acc):.1f} % | '
            f'{sum(r["sequence_right"] for r in rs)}/{len(rs)} | {median([r["ate_xy"] for r in rs]):.3f} | '
            f'{max(r["ate_xy"] for r in rs):.3f} | {median([r["keyframes"] for r in rs])} |')


def main():
    ap = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    ap.add_argument('--build', default='build')
    ap.add_argument('--out', default='baro_sweep')
    ap.add_argument('--seeds', type=int, nargs='+', default=[1, 2, 3, 4, 5])
    ap.add_argument('--stairs', action='store_true', help='the 4-floor building with a switchback stair')
    ap.add_argument('--noise', type=float, nargs='+', default=[0.05, 0.15, 0.3, 0.45, 0.6])
    ap.add_argument('--fixed-windows', action='store_true', help='floor tracker without noise-adaptive windows')
    ap.add_argument('--drift', type=float, nargs='+', default=[0.0, 2.0, 8.0, 20.0, 50.0])
    args = ap.parse_args()
    os.makedirs(args.out, exist_ok=True)

    settings = [(float(n), 2.0) for n in args.noise] + [(0.15, float(d)) for d in args.drift if d != 2.0]
    results = {}
    for noise, drift in settings:
        key = f'{noise}_{drift}'
        results[key] = [one(args.build, args.out, s, noise, drift, args.stairs, args.fixed_windows) for s in args.seeds]
        print(row(f'noise {noise} m, drift {drift} m/h', results[key]), flush=True)
    with open(os.path.join(args.out, 'results.json'), 'w') as f:
        json.dump(results, f, indent=1)

    building = '4-floor building, switchback stair' if args.stairs else '3-floor building, lift'
    if args.fixed_windows:
        building += ', fixed windows'
    head = ['| barometer | floor labels, median | worst seed | sequence right | ATE xy (m), median | worst (m) '
            '| keyframes |', '|---|---|---|---|---|---|---|']
    lines = [f'## Barometer noise and drift ({building}, {len(args.seeds)} seeds)', '', '### White noise (drift 2 m/h)',
             ''] + head
    lines += [row(f'{n} m', results[f'{n}_2.0']) for n in args.noise]
    lines += ['', '### Drift (noise 0.15 m)', ''] + head
    lines += [row(f'{d:g} m/h', results[f'0.15_{float(d)}']) for d in args.drift]
    t = [r['timing'] for rs in results.values() for r in rs]
    lines += ['', f'Processing time per scan over all runs: median {median([x["median_ms"] for x in t]):.2f} ms, '
              f'mean {median([x["mean_ms"] for x in t]):.2f} ms, 95th percentile {median([x["p95_ms"] for x in t]):.2f} ms, '
              f'max {max(x["max_ms"] for x in t):.1f} ms (one core; scan simulation not included).']
    text = '\n'.join(lines)
    with open(os.path.join(args.out, 'sweep.md'), 'w') as f:
        f.write(text + '\n')
    print(text)


if __name__ == '__main__':
    main()
