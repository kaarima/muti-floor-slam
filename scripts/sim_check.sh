#!/usr/bin/env bash
# Whole pipeline without ROS: the core simulator's building tour (floors
# 0 -> 1 -> 2 -> 0 by lift) through MultiFloorSlam, then trajectory and map
# evaluation against the simulator's ground truth.
#   scripts/sim_check.sh [BUILD_DIR=build] [OUTPUT_DIR=sim_run] [SEED=1]
set -euo pipefail
root=$(cd "$(dirname "$0")/.." && pwd)
build=${1:-build} out=${2:-sim_run} seed=${3:-1}
"$build/mfslam_run_sim" "$out" "$seed"
echo "---- wheel odometry alone (x, y, yaw) ----"
python3 "$root/eval/evaluate.py" "$out/odometry.tum" "$out/ground_truth.tum" --planar
echo "---- mfslam trajectory ----"
python3 "$root/eval/evaluate.py" "$out/estimate.tum" "$out/ground_truth.tum" --floors "$out/floors.csv" \
  --num-floors 3 --expect-floors 0,1,2,0 --min-floor-accuracy 0.95 --max-ate 0.15 --json "$out/result.json"
echo "---- mfslam maps ----"
status=0
for k in 0 1 2; do
  python3 "$root/eval/map_quality.py" "$out/maps/floor_$k.yaml" --walls "$out/walls/floor_$k.txt" \
    --estimate "$out/estimate.tum" --ground-truth "$out/ground_truth.tum" \
    --min-f1 0.85 --json "$out/map_floor_$k.json" || status=1
done
exit $status
