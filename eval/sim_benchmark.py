#!/usr/bin/env python3
"""mfslam against baselines on the core simulator's building tour (no ROS).

  eval/sim_benchmark.py [--build build] [--out sim_benchmark] [--seeds 1 2 3 4 5] [--identical | --stairs]

Every system sees the same scans and wheel odometry for a seed (the tour of
the 3-floor building: floors 0 -> 1 -> 2 -> 0 by lift; with --stairs the
4-floor building: 0 -> 1 -> 2 -> 3 -> 1 -> 0 by a switchback stair). Systems:

  odometry        wheel odometry alone
  kiss_icp        KISS-ICP LiDAR odometry (pip install kiss-icp; skipped if missing)
  slam2d          this repo's single-floor 2D SLAM (ICP + pose graph + loop
                  closure), not aware of floors: one map for the whole building
  mfslam_noloops  mfslam without loop closure
  mfslam_nogrid   mfslam without the building grid heading prior
  mfslam_nocross  mfslam without floor-to-floor alignment through shared walls
  mfslam          full system

Trajectory: planar ATE after alignment (x, y, yaw; floor-unaware systems have
no z). Maps: every system's map is drawn by mfslam_build_map from its own
trajectory (mfslam: its per-floor maps); a floor-unaware system's single map
is scored against the walls of all floors, mfslam's per-floor maps against
their own floor. Writes OUT/results.json and OUT/comparison.md.
"""

import argparse
import importlib.util
import json
import os
import subprocess
import sys

HERE = os.path.dirname(os.path.abspath(__file__))
SYSTEMS = ['odometry', 'kiss_icp', 'slam2d', 'mfslam_noloops', 'mfslam_nogrid', 'mfslam_nocross', 'mfslam']
LABEL = {
    'odometry': 'Wheel odometry',
    'kiss_icp': 'KISS-ICP (LiDAR odometry)',
    'slam2d': '2D SLAM, floor-unaware (ours, single map)',
    'mfslam_noloops': 'mfslam without loop closure',
    'mfslam_nogrid': 'mfslam without grid prior',
    'mfslam_nocross': 'mfslam without floor-to-floor alignment',
    'mfslam': 'mfslam (full)',
}


def run(cmd, **kw):
    r = subprocess.run(cmd, capture_output=True, text=True, **kw)
    if r.returncode not in (0, 1):  # 1: a threshold failed, results still written
        sys.stderr.write(r.stdout + r.stderr)
        raise RuntimeError(f'failed: {" ".join(cmd)}')
    return r


def floor_args(d):
    path = f'{d}/floor_heights.txt'
    if os.path.exists(path):
        with open(path) as f:
            return ['--floor-heights', ','.join(line.strip() for line in f if line.strip())]
    return ['--num-floors', '3']


def evaluate(d, floors=False, floors_file='floors.csv', name='planar'):
    cmd = [sys.executable, os.path.join(HERE, 'evaluate.py'), f'{d}/estimate.tum', f'{d}/ground_truth.tum',
           '--planar', '--json', f'{d}/{name}.json']
    if floors:
        cmd += ['--floors', f'{d}/{floors_file}'] + floor_args(d)
    run(cmd)
    with open(f'{d}/{name}.json') as f:
        return json.load(f)


def map_score(d, map_yaml, walls, name):
    cmd = [sys.executable, os.path.join(HERE, 'map_quality.py'), map_yaml, '--estimate', f'{d}/estimate.tum',
           '--ground-truth', f'{d}/ground_truth.tum', '--json', f'{d}/map_{name}.json']
    for w in walls:
        cmd += ['--walls', w]
    run(cmd)
    with open(f'{d}/map_{name}.json') as f:
        return json.load(f)['quality']['f1']


def run_system(system, seed, base, build, scans_dir, world=()):
    d = os.path.join(base, f'{system}_seed{seed}')
    os.makedirs(d, exist_ok=True)
    walls = sorted(os.path.join(scans_dir, 'walls', w) for w in os.listdir(os.path.join(scans_dir, 'walls')))
    sim = os.path.join(build, 'mfslam_run_sim')
    if system.startswith('mfslam'):
        extra = {'mfslam': [], 'mfslam_nogrid': ['--no-grid'], 'mfslam_noloops': ['--no-loops'],
                 'mfslam_nocross': ['--no-cross-floor']}[system]
        run([sim, d, str(seed)] + extra + list(world))
        res = evaluate(d, floors=True)
        refined = evaluate(d, floors=True, floors_file='floors_refined.csv', name='planar_refined')
        f1 = [map_score(d, f'{d}/maps/floor_{k}.yaml', [walls[k]], f'floor_{k}') for k in range(len(walls))]
    else:
        for name in ('ground_truth.tum', 'odometry.tum'):
            src = os.path.join(scans_dir, name)
            with open(src) as a, open(os.path.join(d, name), 'w') as b:
                b.write(a.read())
        if system == 'odometry':
            os.replace(f'{d}/odometry.tum', f'{d}/estimate.tum')
        elif system == 'slam2d':
            run([sim, d, str(seed), '--slam2d'] + list(world))
        elif system == 'kiss_icp':
            os.symlink(os.path.abspath(f'{scans_dir}/scans.txt'), f'{d}/scans.txt')
            run([sys.executable, os.path.join(HERE, 'baselines', 'kiss_icp_sim.py'), d])
        res = evaluate(d)
        run([os.path.join(build, 'mfslam_build_map'), f'{scans_dir}/scans.txt', f'{d}/estimate.tum',
             f'{d}/trajectory_map.yaml'])
        f1 = [map_score(d, f'{d}/trajectory_map.yaml', walls, 'all')]
    out = {'ate_xy': res['ate']['rmse_xy'], 'ate_max': res['ate']['max'], 'yaw_rmse': res['ate']['yaw_rmse'],
           'rpe_percent': res['rpe']['trans_percent'], 'map_f1': f1}
    if res.get('floors'):
        out['floor_accuracy'] = res['floors']['accuracy']
        out['floor_sequence'] = res['floors']['sequence']
        out['floor_accuracy_refined'] = refined['floors']['accuracy']
    return out


def main():
    ap = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    ap.add_argument('--build', default='build')
    ap.add_argument('--out', default='sim_benchmark')
    ap.add_argument('--seeds', type=int, nargs='+', default=[1, 2, 3, 4, 5])
    ap.add_argument('--systems', nargs='+', default=SYSTEMS)
    ap.add_argument('--identical', action='store_true', help='building with identical floors (no furniture)')
    ap.add_argument('--stairs', action='store_true', help='the second building: 4 floors and a switchback stair')
    ap.add_argument('--table-only', action='store_true', help='rewrite comparison.md from OUT/results.json')
    args = ap.parse_args()
    if args.table_only:
        with open(os.path.join(args.out, 'results.json')) as f:
            write_table({s: {int(k): v for k, v in r.items()} for s, r in json.load(f).items()}, args.out,
                        args.identical, args.stairs)
        return
    systems = list(args.systems)
    if 'kiss_icp' in systems and importlib.util.find_spec('kiss_icp') is None:
        print('kiss-icp not installed, skipping it (pip install kiss-icp)')
        systems.remove('kiss_icp')

    world = (['--identical'] if args.identical else []) + (['--stairs'] if args.stairs else [])
    results = {s: {} for s in systems}
    for seed in args.seeds:
        scans_dir = os.path.join(args.out, f'scans_seed{seed}')
        run([os.path.join(args.build, 'mfslam_run_sim'), scans_dir, str(seed), '--save-scans'] + world)
        for s in systems:
            results[s][seed] = run_system(s, seed, args.out, args.build, scans_dir, world)
            r = results[s][seed]
            print(f'seed {seed} {s:15s} ATE xy {r["ate_xy"]:.3f} m, max {r["ate_max"]:.3f} m, '
                  f'map F1 {" / ".join(f"{v:.3f}" for v in r["map_f1"])}', flush=True)

    with open(os.path.join(args.out, 'results.json'), 'w') as f:
        json.dump(results, f, indent=1)
    write_table(results, args.out, args.identical, args.stairs)


def median(v):
    v = sorted(v)
    n = len(v)
    return v[n // 2] if n % 2 else 0.5 * (v[n // 2 - 1] + v[n // 2])


def write_table(results, out, identical=False, stairs=False):
    n = max(len(r) for r in results.values())
    kind = 'identical floors' if identical else 'floors with different furniture'
    building = '4-floor building with a switchback stair' if stairs else '3-floor building'
    lines = [f'## Core simulator, {building} tour ({kind}), {n} seed{"s" if n > 1 else ""}', '',
             '| system | ATE xy RMSE (m) | worst seed (m) | yaw RMSE (deg) | RPE (% of 1 m) | floor labels '
             '| map score F1 | worst map |',
             '|---|---|---|---|---|---|---|---|']
    for s in SYSTEMS:
        if s not in results:
            continue
        rs = list(results[s].values())
        ate = [r['ate_xy'] for r in rs]
        f1 = [v for r in rs for v in r['map_f1']]
        fl = [r['floor_accuracy'] for r in rs if 'floor_accuracy' in r]
        flr = [r['floor_accuracy_refined'] for r in rs if 'floor_accuracy_refined' in r]
        lines.append(f'| {LABEL[s]} | {median(ate):.3f} | {max(ate):.3f} | '
                     f'{median([r["yaw_rmse"] for r in rs]) * 57.29578:.2f} | '
                     f'{median([r["rpe_percent"] for r in rs]):.2f} | '
                     f'{(f"{100 * min(fl):.1f} %") if fl else "n/a"}'
                     f'{(f" ({100 * min(flr):.1f} %)") if flr else ""} | {median(f1):.3f} | {min(f1):.3f} |')
    lines += ['', 'Medians over seeds (floor labels: worst seed, online decisions; in brackets: at the arrival '
              'times the tracker refines afterwards). Planar ATE after a 4-DoF alignment of the whole '
              'trajectory. Map score: F1 of precision and recall against the true walls, 0.1 m tolerance '
              '(eval/map_quality.py); mfslam: one map per floor against that floor (median and worst over floors '
              'and seeds); floor-unaware systems: one map, built from their trajectory, against the walls of all '
              'floors.']
    text = '\n'.join(lines)
    with open(os.path.join(out, 'comparison.md'), 'w') as f:
        f.write(text + '\n')
    print(text)


if __name__ == '__main__':
    main()
