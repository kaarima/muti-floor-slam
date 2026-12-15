#!/usr/bin/env python3
"""Map quality of a saved occupancy grid against the true walls.

  eval/map_quality.py MAP.yaml (--walls WALLS.txt | --building-floor K)
                      [--estimate EST.tum --ground-truth GT.tum]
                      [--tolerance 0.1] [--wall-thickness 0.1]
                      [--min-precision P] [--min-f1 F] [--json result.json]

WALLS.txt: true walls of that floor, "x0 y0 x1 y1" per line, world frame.
--building-floor K: the walls of floor K of the Gazebo building (the layout in
sim/layouts plus that floor's furniture from sim/generate_world.py, 0.1 m
thick unless --wall-thickness says otherwise). Use --building-floor all for a
2D system that keeps one map for every floor: every floor's furniture counts.
With --estimate and --ground-truth, the map is moved into the world frame by
the same 4-DoF alignment as the ATE; without them map frame = world frame.
Exit status 1 if a threshold given on the command line is not met.
"""

import argparse
import json
import os
import sys

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
from mfslam_eval.map_quality import load_map, map_quality, read_segments, rectangle  # noqa: E402
from mfslam_eval.trajectory import alignment, load_tum  # noqa: E402

SIM = os.path.join(HERE, '..', 'sim')


def building_walls(floor):
    """Walls of the Gazebo building's floor `floor` (int or 'all')."""
    sys.path.insert(0, SIM)
    import generate_world  # noqa: E402  (sim/ is not a package)
    walls = [read_segments(generate_world.DEFAULT_LAYOUT)]
    extras = generate_world.FLOOR_EXTRAS
    keys = sorted(extras) if floor == 'all' else [int(floor)]
    for k in keys:
        walls += [rectangle(*r) for r in extras.get(k, [])]
    return np.concatenate(walls), generate_world.WALL_THICKNESS


def main():
    ap = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    ap.add_argument('map', help='map YAML (map_server format)')
    src = ap.add_mutually_exclusive_group(required=True)
    src.add_argument('--walls', action='append', help='true walls, x0 y0 x1 y1 per line (repeatable)')
    src.add_argument('--building-floor', help='floor of the Gazebo building (number or "all")')
    ap.add_argument('--estimate', help='estimated trajectory (TUM), for the alignment')
    ap.add_argument('--ground-truth', help='ground-truth trajectory (TUM), for the alignment')
    ap.add_argument('--max-dt', type=float, default=0.05)
    ap.add_argument('--tolerance', type=float, default=0.1, help='m from a wall surface')
    ap.add_argument('--wall-thickness', type=float)
    ap.add_argument('--min-precision', type=float)
    ap.add_argument('--min-f1', type=float)
    ap.add_argument('--json', help='write the results here')
    args = ap.parse_args()

    if args.building_floor is not None:
        walls, thickness = building_walls(args.building_floor)
    else:
        walls, thickness = np.concatenate([read_segments(p) for p in args.walls]), 0.0
    if args.wall_thickness is not None:
        thickness = args.wall_thickness

    map_to_world = (0.0, 0.0, 0.0)
    if args.estimate or args.ground_truth:
        if not (args.estimate and args.ground_truth):
            ap.error('--estimate and --ground-truth go together')
        yaw, t = alignment(load_tum(args.estimate), load_tum(args.ground_truth), args.max_dt)
        map_to_world = (yaw, float(t[0]), float(t[1]))

    q = map_quality(load_map(args.map), walls, tolerance=args.tolerance, wall_thickness=thickness,
                    map_to_world=map_to_world)
    print(f'{os.path.basename(args.map)}: map score (F1) {q.f1:.3f}, precision {q.precision:.3f}, '
          f'recall {q.recall:.3f} (completeness {q.completeness:.3f}), '
          f'occupied cell error mean {q.mean_error:.3f} m / rms {q.rms_error:.3f} m, '
          f'{q.occupied_cells} occupied cells, tolerance {q.tolerance:g} m')

    failures = []
    if args.min_precision is not None and q.precision < args.min_precision:
        failures.append(f'map precision {q.precision:.3f} < {args.min_precision}')
    if args.min_f1 is not None and q.f1 < args.min_f1:
        failures.append(f'map score {q.f1:.3f} < {args.min_f1}')
    if args.json:
        with open(args.json, 'w') as f:
            json.dump({'map': args.map, 'map_to_world': map_to_world, 'wall_thickness': thickness,
                       'quality': q.__dict__, 'failures': failures}, f, indent=2)
    for msg in failures:
        print('FAIL:', msg)
    return 1 if failures else 0


if __name__ == '__main__':
    sys.exit(main())
