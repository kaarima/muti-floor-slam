#!/usr/bin/env bash
# End-to-end check: runs the simulator demo at 10x and verifies that
# mfslam_node detected both floor changes and can save its maps.
# Usage (after sourcing the workspace): ros2/mfslam_ros/test/demo_check.sh
set -uo pipefail
out=$(mktemp -d)
log="$out/launch.log"
ros2 launch mfslam_ros demo.launch.py speed:=10.0 rviz:=false save_directory:="$out/maps" > "$log" 2>&1 &
pid=$!

# Wait for the scenario to end (about 300 s simulated).
echo "demo started, waiting for the scenario to finish"
for i in $(seq 1 90); do
  grep -q "scenario finished" "$log" && break
  if [ $((i % 15)) -eq 0 ]; then echo "  ${i}s: $(grep -c 'now on floor' "$log") floor messages so far"; fi
  sleep 1
done
sleep 3
echo "saving maps"
timeout 30 ros2 service call /mfslam/save_maps std_srvs/srv/Trigger > "$out/save.txt" 2>&1 \
  || echo "service call failed or timed out" >> "$out/save.txt"
echo "stopping the demo"
kill -INT $pid
for _ in $(seq 1 10); do kill -0 $pid 2>/dev/null || break; sleep 1; done
kill -KILL $pid 2>/dev/null; wait $pid 2>/dev/null

echo "---- launch log (mfslam lines) ----"
grep -E "mfslam|floor|scenario|ERROR|error|died|terminate" "$log" | tail -30
echo "---- save ----"; cat "$out/save.txt"; ls -la "$out/maps" 2>/dev/null

ok=1
grep -q "scenario finished" "$log" || { echo "FAIL: scenario did not finish"; ok=0; }
grep -q "now on floor 1" "$log" || { echo "FAIL: floor change to 1 not detected"; ok=0; }
[ "$(grep -c "now on floor 0" "$log")" -ge 2 ] || { echo "FAIL: return to floor 0 not detected"; ok=0; }
ls "$out/maps/floor_0.pgm" "$out/maps/floor_1.pgm" "$out/maps/graph.txt" > /dev/null 2>&1 || { echo "FAIL: maps not saved"; ok=0; }
[ $ok -eq 1 ] && echo "demo check passed"
[ $ok -eq 1 ]
