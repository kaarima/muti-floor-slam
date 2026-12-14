#!/usr/bin/env bash
# Runs the Gazebo tour with mfslam and the baselines and writes a comparison.
#   ros2/mfslam_gazebo/test/benchmark.sh [ROUTE=full] [OUTPUT_DIR=benchmark]
set -uo pipefail
here=$(cd "$(dirname "$0")" && pwd)
evaldir="$here/../../../eval"
route=${1:-full}
out=${2:-benchmark}
mkdir -p "$out"
for system in mfslam slam_toolbox; do
  if "$here/run_tour.sh" "$system" "$route" "$out/$system" 2400; then
    floors=()
    [ "$system" = mfslam ] && floors=(--floors "$out/$system/floors.csv" --num-floors 3)
    # Same 2D comparison for everyone, plus the full 4-DoF one for mfslam.
    python3 "$evaldir/evaluate.py" "$out/$system/estimate.tum" "$out/$system/ground_truth.tum" --planar \
      "${floors[@]}" --json "$out/$system/planar.json"
    [ "$system" = mfslam ] && python3 "$evaldir/evaluate.py" "$out/$system/estimate.tum" \
      "$out/$system/ground_truth.tum" "${floors[@]}" --json "$out/$system/full.json"
  fi
done
python3 "$evaldir/compare.py" "$out"/*/planar.json --title "Gazebo office building, $route tour" | tee "$out/comparison.md"
