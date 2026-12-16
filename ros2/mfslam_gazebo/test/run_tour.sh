#!/usr/bin/env bash
# Runs one headless Gazebo tour with a SLAM system and records it.
#   run_tour.sh SYSTEM ROUTE OUTPUT_DIR [MAX_SECONDS]
# SYSTEM: mfslam | slam_toolbox | rtabmap | strataslam. ROUTE: short | full.
# strataslam needs STRATASLAM_PROFILE (a ground_lidar profile on /points with
# output.publish_tf: false); its saved map is copied to OUTPUT_DIR/strataslam_map.
# SEED (environment, default 0) seeds Gazebo's random numbers (sensor noise).
# Writes OUTPUT_DIR/{estimate.tum, ground_truth.tum, floors.csv, launch.log}.
# Exit status 0 if the tour finished.
set -uo pipefail
system=$1 route=$2 out=$3 max=${4:-1500}
mkdir -p "$out"
log="$out/launch.log"
export PYTHONUNBUFFERED=1 RCUTILS_LOGGING_BUFFERED_STREAM=0

case "$system" in
  mfslam) args=(slam:=true) ;;
  slam_toolbox) args=(slam:=false baseline:=slam_toolbox) ;;
  rtabmap) args=(slam:=false baseline:=rtabmap) ;;
  strataslam) args=(slam:=false baseline:=strataslam lidar3d:=true strataslam_profile:="${STRATASLAM_PROFILE:?}") ;;
  *) echo "unknown system $system"; exit 2 ;;
esac
ros2 launch mfslam_gazebo building.launch.py gui:=false rviz:=false tour:=true tour_route:="$route" \
  record:="$out" seed:="${SEED:-0}" "${args[@]}" > "$log" 2>&1 &
pid=$!

echo "[$system/$route] waiting for the tour to finish (log: $log)"
finished=0
for i in $(seq 1 "$max"); do
  if grep -q "tour finished" "$log"; then finished=1; break; fi
  if grep -q "tour STUCK" "$log"; then grep "tour STUCK" "$log" | tail -1; break; fi
  if ! kill -0 $pid 2>/dev/null; then echo "launch exited early"; break; fi
  if [ "$i" -eq 45 ]; then
    echo "  gz view of the lift topics:"
    timeout 10 gz topic -l 2>&1 | grep -iE "lift|cmd_vel" | sed 's/^/    /'
    timeout 10 gz topic -i -t /lift/cmd_vel 2>&1 | sed 's/^/    /' | head -12
  fi
  if [ $((i % 30)) -eq 0 ]; then
    echo "  ${i}s: $(wc -l < "$out/estimate.tum" 2>/dev/null || echo 0) poses recorded," \
         "last tour message: $(grep -E 'lift to|tour' "$log" | tail -1 | cut -c1-100)"
  fi
  sleep 1
done
sleep 4  # one more map publish (every 2 s) after the tour, for the recorder
if [ "$system" = strataslam ]; then
  timeout 120 ros2 service call /strataslam_node/save_map std_srvs/srv/Trigger | tail -3
  latest=$(ls -td "$HOME"/strataslam_maps/*/ 2>/dev/null | head -1)
  [ -n "$latest" ] && cp -r "$latest" "$out/strataslam_map"
fi

kill -INT $pid
for _ in $(seq 1 15); do kill -0 $pid 2>/dev/null || break; sleep 1; done
kill -KILL $pid 2>/dev/null; pkill -KILL -f "gz sim" 2>/dev/null; pkill -KILL -f parameter_bridge 2>/dev/null
wait $pid 2>/dev/null

echo "---- [$system] launch log (selected lines) ----"
grep -E "mfslam\]|slam_toolbox\]|rtabmap\]|strataslam|tour|lift|reached|floor|ERROR|error|died|poses recorded" "$log" | tail -45
if [ -s "$out/ground_truth.tum" ]; then
  echo "---- ground truth summary ----"
  python3 - "$out/ground_truth.tum" <<'PY'
import sys
rows = [list(map(float, l.split())) for l in open(sys.argv[1]) if l.strip() and not l.startswith('#')]
t = [r[0] for r in rows]; z = [r[3] for r in rows]
print(f"{len(rows)} samples, t {t[0]:.1f}..{t[-1]:.1f} s, z {min(z):.2f}..{max(z):.2f} m")
for k in range(3):
    n = sum(1 for v in z if abs(v - z[0] - 3 * k) < 0.3)
    print(f"  near floor {k}: {n} samples")
PY
  evaldir="$(dirname "$0")/../../../eval"
  for f in estimate odometry; do
    if [ -s "$out/$f.tum" ]; then
      echo "---- $f vs ground truth (planar) ----"
      python3 "$evaldir/evaluate.py" "$out/$f.tum" "$out/ground_truth.tum" --planar || true
    fi
  done
fi
[ $finished -eq 1 ] || { echo "FAIL: tour did not finish"; exit 1; }
