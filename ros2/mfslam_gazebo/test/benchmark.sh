#!/usr/bin/env bash
# Runs the Gazebo tour with mfslam and the baselines and writes a comparison.
#   ros2/mfslam_gazebo/test/benchmark.sh [ROUTE=full] [OUTPUT_DIR=benchmark]
set -uo pipefail
here=$(cd "$(dirname "$0")" && pwd)
evaldir="$here/../../../eval"
route=${1:-full}
out=${2:-benchmark}
mkdir -p "$out"
for system in mfslam slam_toolbox rtabmap; do
  if "$here/run_tour.sh" "$system" "$route" "$out/$system" 2400; then
    floors=()
    [ "$system" = mfslam ] && floors=(--floors "$out/$system/floors.csv" --num-floors 3)
    # Same 2D comparison for everyone, plus the full 4-DoF one for mfslam.
    python3 "$evaldir/evaluate.py" "$out/$system/estimate.tum" "$out/$system/ground_truth.tum" --planar \
      "${floors[@]}" --json "$out/$system/planar.json"
    [ "$system" = mfslam ] && python3 "$evaldir/evaluate.py" "$out/$system/estimate.tum" \
      "$out/$system/ground_truth.tum" "${floors[@]}" --json "$out/$system/full.json"
    # Map quality: mfslam keeps one map per floor; a 2D system keeps one map
    # for the whole building, judged against every floor's walls.
    align=(--estimate "$out/$system/estimate.tum" --ground-truth "$out/$system/ground_truth.tum")
    if [ "$system" = mfslam ]; then
      for k in 0 1 2; do
        [ -s "$out/$system/maps/floor_$k.yaml" ] && python3 "$evaldir/map_quality.py" \
          "$out/$system/maps/floor_$k.yaml" --building-floor "$k" "${align[@]}" --json "$out/$system/map_floor_$k.json"
      done
    elif [ -s "$out/$system/maps/map.yaml" ]; then
      python3 "$evaldir/map_quality.py" "$out/$system/maps/map.yaml" --building-floor all "${align[@]}" \
        --json "$out/$system/map_all.json"
    fi
  fi
done
python3 "$evaldir/compare.py" "$out"/*/planar.json --title "Gazebo office building, $route tour" | tee "$out/comparison.md"
