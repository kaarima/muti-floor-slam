#!/usr/bin/env bash
# End-to-end Gazebo check: short tour (floor 0 -> 1 -> 0 by lift) with
# mfslam_node, recorded and evaluated against Gazebo's ground truth.
# Usage (after sourcing the workspace, from the repository root):
#   ros2/mfslam_gazebo/test/gazebo_check.sh [OUTPUT_DIR]
set -uo pipefail
out=${1:-$(mktemp -d)}
mkdir -p "$out"
log="$out/launch.log"
export PYTHONUNBUFFERED=1 RCUTILS_LOGGING_BUFFERED_STREAM=0

ros2 launch mfslam_gazebo building.launch.py gui:=false rviz:=false slam:=true tour:=true \
  tour_route:=short record:="$out" > "$log" 2>&1 &
pid=$!

echo "waiting for the tour to finish (log: $log)"
finished=0
for i in $(seq 1 900); do
  if grep -q "tour finished" "$log"; then finished=1; break; fi
  if ! kill -0 $pid 2>/dev/null; then echo "launch exited early"; break; fi
  if [ $((i % 30)) -eq 0 ]; then
    echo "  ${i}s: $(wc -l < "$out/estimate.tum" 2>/dev/null || echo 0) poses recorded," \
         "$(grep -c 'now on floor' "$log") floor messages, last tour step: $(grep -E 'lift to|tour' "$log" | tail -1 | cut -c1-120)"
  fi
  sleep 1
done
sleep 2

echo "stopping"
kill -INT $pid
for _ in $(seq 1 15); do kill -0 $pid 2>/dev/null || break; sleep 1; done
kill -KILL $pid 2>/dev/null; pkill -KILL -f "gz sim" 2>/dev/null; wait $pid 2>/dev/null

echo "---- launch log (selected lines) ----"
grep -E "mfslam\]|tour|lift|floor|ERROR|error|died" "$log" | tail -40

[ $finished -eq 1 ] || { echo "FAIL: tour did not finish"; exit 1; }
python3 "$(dirname "$0")/../../../eval/evaluate.py" "$out/estimate.tum" "$out/ground_truth.tum" \
  --floors "$out/floors.csv" --num-floors 3 --expect-floors 0,1,0 \
  --min-floor-accuracy 0.9 --max-ate 0.2 --json "$out/result.json"
