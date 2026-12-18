#!/usr/bin/env bash
# Runs the Gazebo tour with mfslam and the baselines and writes a comparison.
#   ros2/mfslam_gazebo/test/benchmark.sh [ROUTE=full] [OUTPUT_DIR=benchmark] [SYSTEM...]
# SYSTEMs default to mfslam slam_toolbox rtabmap. The CI workflow runs one system per
# job and compares at the end (eval/compare.py on every */planar.json; with
# several seeds, eval/aggregate_runs.py on seed_*/*/planar.json).
# SEED (environment) seeds Gazebo's sensor noise; see run_tour.sh.
set -uo pipefail
here=$(cd "$(dirname "$0")" && pwd)
evaldir="$here/../../../eval"
route=${1:-full}
out=${2:-benchmark}
mkdir -p "$out"
shift 2 2>/dev/null || shift $#
systems=("$@")
if [ ${#systems[@]} -eq 0 ]; then
  systems=(mfslam slam_toolbox rtabmap)
fi
status=0
for system in "${systems[@]}"; do
  if "$here/run_tour.sh" "$system" "$route" "$out/$system" 2400; then
    floors=()
    # Floor labels: mfslam's own (the baselines have none).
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
  else
    status=1
  fi
done
results=("$out"/*/planar.json)
if [ -e "${results[0]}" ]; then
  python3 "$evaldir/compare.py" "${results[@]}" --title "Gazebo office building, $route tour" | tee "$out/comparison.md"
else
  echo "no finished tour to compare" | tee "$out/comparison.md"
fi
exit $status
