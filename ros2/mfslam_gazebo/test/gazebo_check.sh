#!/usr/bin/env bash
# CI check: short tour (floor 0 -> 1 -> 0 by lift) with mfslam_node, evaluated
# against Gazebo's ground truth.
#   ros2/mfslam_gazebo/test/gazebo_check.sh [OUTPUT_DIR]
set -uo pipefail
here=$(cd "$(dirname "$0")" && pwd)
out=${1:-$(mktemp -d)}
"$here/run_tour.sh" mfslam short "$out" 900 || exit 1
if [ -s "$out/odometry.tum" ]; then
  echo "---- wheel odometry alone (x, y, yaw; for comparison) ----"
  python3 "$here/../../../eval/evaluate.py" "$out/odometry.tum" "$out/ground_truth.tum" --planar --timeline 20 \
    --json "$out/odometry.json"
fi
echo "---- mfslam ----"
python3 "$here/../../../eval/evaluate.py" "$out/estimate.tum" "$out/ground_truth.tum" \
  --floors "$out/floors.csv" --num-floors 3 --expect-floors 0,1,0 \
  --min-floor-accuracy 0.9 --max-ate 0.2 --json "$out/result.json" --timeline 10
status=$?
echo "---- mfslam maps (last map the recorder saved per floor) ----"
for k in 0 1; do
  if [ -s "$out/maps/floor_$k.yaml" ]; then
    python3 "$here/../../../eval/map_quality.py" "$out/maps/floor_$k.yaml" --building-floor "$k" \
      --estimate "$out/estimate.tum" --ground-truth "$out/ground_truth.tum" --min-f1 0.85 \
      --json "$out/map_floor_$k.json" \
      || status=1
  else
    echo "FAIL: no map saved for floor $k"; status=1
  fi
done
exit $status
