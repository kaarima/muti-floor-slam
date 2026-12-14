#!/usr/bin/env bash
# CI check: short tour (floor 0 -> 1 -> 0 by lift) with mfslam_node, evaluated
# against Gazebo's ground truth.
#   ros2/mfslam_gazebo/test/gazebo_check.sh [OUTPUT_DIR]
set -uo pipefail
here=$(cd "$(dirname "$0")" && pwd)
out=${1:-$(mktemp -d)}
"$here/run_tour.sh" mfslam short "$out" 900 || exit 1
python3 "$here/../../../eval/evaluate.py" "$out/estimate.tum" "$out/ground_truth.tum" \
  --floors "$out/floors.csv" --num-floors 3 --expect-floors 0,1,0 \
  --min-floor-accuracy 0.9 --max-ate 0.2 --json "$out/result.json" --timeline 10
