#!/usr/bin/env bash
# Writes the multi-floor benchmark sequences of the core simulator, so any
# SLAM system can run on them without this repository's code:
#   open_benchmark/make_dataset.sh [OUTPUT_DIR=dataset] [SEEDS="1 2 3 4 5"]
# Needs the core tools: cmake -S core -B build && cmake --build build -j
set -euo pipefail
root=$(cd "$(dirname "$0")/.." && pwd)
out=${1:-dataset}
seeds=${2:-"1 2 3 4 5"}
sim="${BUILD_DIR:-$root/build}/mfslam_run_sim"
[ -x "$sim" ] || { echo "missing $sim: build core first"; exit 1; }
for world in distinct identical; do
  flag=(); [ "$world" = identical ] && flag=(--identical)
  for s in $seeds; do
    d="$out/${world}_seed$s"
    "$sim" "$d" "$s" --save-scans "${flag[@]}" > /dev/null
    # Keep the sensor data and the ground truth, drop mfslam's own outputs.
    rm -rf "$d/maps" "$d/estimate.tum" "$d/keyframes.tum" "$d/floors.csv"
    python3 - "$d" "$world" "$s" <<'PY'
import sys
d, world, seed = sys.argv[1:]
gt = [l.split() for l in open(f'{d}/ground_truth.tum')]
with open(f'{d}/floors_truth.csv', 'w') as f:
    last, run = None, []  # a floor counts once the robot stays on it for 1 s
    for r in gt:
        z = float(r[3])
        k = round(z / 3.0)
        on = abs(z - 3.0 * k) < 0.05
        run = run + [(float(r[0]), k)] if on and (not run or run[-1][1] == k) else ([(float(r[0]), k)] if on else [])
        if len(run) >= 10 and k != last:
            f.write(f'{run[0][0]:.3f} {k}\n')
            last = k
with open(f'{d}/README', 'w') as f:
    f.write(f'mfslam open benchmark, core simulator, {world} floors, seed {seed}\n'
            'scans.txt        2D LiDAR, 10 Hz: t angle_min angle_increment ranges... (0 = no return), sensor = base frame\n'
            'odometry.tum     wheel odometry at the scan times (TUM: t x y z qx qy qz qw), drifts\n'
            'barometer.txt    t altitude (m), 20 Hz, noise and weather-like drift\n'
            'ground_truth.tum true pose at the scan times, world frame\n'
            'floors_truth.csv t floor at the start and at every arrival on a floor (floor height 3 m)\n'
            'walls/floor_k.txt true walls of floor k (x0 y0 x1 y1), for the map score\n')
PY
    echo "$d"
  done
done
