#!/usr/bin/env python3
"""Evaluates a SLAM trajectory against ground truth.

  eval/evaluate.py EST.tum GT.tum [--floors floors.csv] [--floor-height 3.0]
                   [--num-floors 3] [--max-ate 0.15] [--min-floor-accuracy 0.95]
                   [--expect-floors 0,1,0] [--json result.json] [--timeline 5]

floors.csv: "t floor" per line, written whenever the estimated floor changes
(first line = start). Ground-truth floor heights are taken relative to the
first ground-truth sample: floor k at z0 + k * floor_height.
Exit status 1 if a threshold given on the command line is not met.
"""

import argparse
import json
import math
import os
import sys

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from mfslam_eval.trajectory import ate, error_timeline, floor_accuracy, load_tum, planar, rpe  # noqa: E402


def load_floors(path, ignore=(), same=None):
    """(t, floor) per line. Floors in `ignore` are a system's "no floor now"
    value (StrataSLAM's -1 between floors): the last floor is kept, as mfslam
    keeps its floor until a change is confirmed. `same` maps a floor id to the
    id it is joined with (a system's own same-level decision made offline)."""
    same = same or {}
    events = []
    with open(path) as f:
        for line in f:
            line = line.strip()
            if line and not line.startswith('#'):
                t, floor = line.split()[:2]
                floor = int(floor)
                if floor in ignore and events:
                    continue
                events.append((float(t), same.get(floor, floor)))
    return events


def main():
    ap = argparse.ArgumentParser(description='ATE / RPE / floor accuracy of a SLAM run')
    ap.add_argument('estimate')
    ap.add_argument('ground_truth')
    ap.add_argument('--floors', help='estimated floor changes (t floor per line)')
    ap.add_argument('--floor-height', type=float, default=3.0)
    ap.add_argument('--num-floors', type=int, default=3)
    ap.add_argument('--floor-heights', help='floor heights above the first, comma separated (uneven floors); '
                    'overrides --floor-height and --num-floors')
    ap.add_argument('--max-dt', type=float, default=0.05, help='s, timestamp association tolerance')
    ap.add_argument('--rpe-delta', type=float, default=1.0, help='m of path per RPE segment')
    ap.add_argument('--max-ate', type=float)
    ap.add_argument('--min-floor-accuracy', type=float)
    ap.add_argument('--ignore-floor', type=int, action='append', default=[],
                    help='floor value meaning "between floors": the last floor is kept (repeatable)')
    ap.add_argument('--same-floor', action='append', default=[], metavar='A,B',
                    help='floor B is floor A (an offline same-level join; repeatable)')
    ap.add_argument('--expect-floors', help='expected sequence of floors, e.g. 0,1,0')
    ap.add_argument('--planar', action='store_true',
                    help='compare x, y, yaw only (2D SLAM without z, e.g. slam_toolbox)')
    ap.add_argument('--json', help='write the results here')
    ap.add_argument('--timeline', type=float, metavar='SECONDS',
                    help='also print aligned estimate vs ground truth every SECONDS')
    args = ap.parse_args()

    est, gt_full = load_tum(args.estimate), load_tum(args.ground_truth)
    gt = gt_full
    if args.planar:
        est, gt = planar(est), planar(gt_full)
    a = ate(est, gt, max_dt=args.max_dt)
    r = rpe(est, gt, delta=args.rpe_delta, max_dt=args.max_dt)
    path_length = float(sum(((gt_full.xyz[1:] - gt_full.xyz[:-1]) ** 2).sum(axis=1) ** 0.5))
    res = {
        'planar': args.planar,
        'poses': {'estimate': len(est), 'ground_truth': len(gt), 'matched': a.pairs},
        'path_length_m': path_length,
        'ate': a.__dict__,
        'rpe': r.__dict__,
    }
    print(f'{a.pairs} matched poses over {path_length:.1f} m of path')
    print(f'ATE  rmse {a.rmse:.3f} m (xy {a.rmse_xy:.3f}, z {a.rmse_z:.3f}), max {a.max:.3f} m, '
          f'yaw rmse {a.yaw_rmse:.4f} rad')
    print(f'RPE  {r.trans_rmse:.3f} m per {args.rpe_delta:g} m ({r.trans_percent:.2f} %), '
          f'yaw {r.yaw_rmse:.4f} rad, {r.segments} segments')

    if args.timeline:
        print('    t |  ground truth x      y      z    yaw |      estimate x      y      z    yaw | error')
        for t, g, gy, e, ey, err in error_timeline(est, gt, args.timeline, args.max_dt):
            print(f'{t:5.0f} | {g[0]:13.2f} {g[1]:6.2f} {g[2]:6.2f} {math.degrees(gy):6.0f} | '
                  f'{e[0]:13.2f} {e[1]:6.2f} {e[2]:6.2f} {math.degrees(ey):6.0f} | {err:5.2f}')

    failures = []
    if args.floors:
        z0 = float(gt_full.xyz[0, 2])
        if args.floor_heights:
            heights = [z0 + float(h) for h in args.floor_heights.split(',')]
        else:
            heights = [z0 + k * args.floor_height for k in range(args.num_floors)]
        same = {int(b): int(a) for a, b in (x.split(',') for x in args.same_floor)}
        f = floor_accuracy(load_floors(args.floors, set(args.ignore_floor), same), gt_full, heights)
        res['floors'] = f.__dict__
        print(f'floor labels correct {100 * f.accuracy:.1f} % of {f.samples} on-floor samples, '
              f'estimated sequence {f.sequence}')
        if args.min_floor_accuracy is not None and f.accuracy < args.min_floor_accuracy:
            failures.append(f'floor accuracy {f.accuracy:.3f} < {args.min_floor_accuracy}')
        if args.expect_floors is not None:
            expected = [int(x) for x in args.expect_floors.split(',')]
            if f.sequence != expected:
                failures.append(f'floor sequence {f.sequence} != expected {expected}')
    if args.max_ate is not None and a.rmse > args.max_ate:
        failures.append(f'ATE {a.rmse:.3f} m > {args.max_ate} m')

    res['failures'] = failures
    if args.json:
        with open(args.json, 'w') as fh:
            json.dump(res, fh, indent=2)
    for msg in failures:
        print('FAIL:', msg)
    return 1 if failures else 0


if __name__ == '__main__':
    sys.exit(main())
