#!/usr/bin/env bash
# CI check: the lift platform follows its speed command, without the robot.
#   ros2/mfslam_gazebo/test/lift_check.sh [WORLD.sdf]
# 1. Gazebo alone: `gz topic` sends 0.5 m/s on /lift/cmd_vel until the
#    platform passes floor 1 (3 m), then 0.
# 2. Through ros_gz_bridge (if ROS is sourced): `ros2 topic pub` sends
#    -0.5 m/s, the platform must come back down to the bottom.
# Prints the platform position as it goes, so a failure shows which layer
# (controller/physics or bridge) is broken.
set -uo pipefail
world=${1:-$(ros2 pkg prefix mfslam_gazebo)/share/mfslam_gazebo/worlds/office_building.sdf}
bridge_config=$(ros2 pkg prefix mfslam_gazebo 2>/dev/null)/share/mfslam_gazebo/config/bridge.yaml
log=$(mktemp)
status=0

gz sim -s -r -v 3 --headless-rendering "$world" > "$log" 2>&1 &
gz_pid=$!
bridge_pid=

cleanup() {
  [ -n "$bridge_pid" ] && kill -INT "$bridge_pid" 2>/dev/null
  kill -INT "$gz_pid" 2>/dev/null
  sleep 2
  kill -KILL "$gz_pid" 2>/dev/null
  pkill -KILL -f "gz sim" 2>/dev/null
  pkill -KILL -f parameter_bridge 2>/dev/null
}
trap cleanup EXIT

# Platform position (m) from the joint state (gz.msgs.Model, axis1.position).
position() {
  timeout 5 gz topic -e -t /lift/joint_state -n 1 2>/dev/null | awk '/position: -?[0-9]/ {print $2; exit}'
}

# wait_for CONDITION SECONDS: 0 once the platform position p satisfies the
# python CONDITION (e.g. "p >= 3.0").
wait_for() {
  local cond=$1 seconds=$2 p
  for i in $(seq 1 "$seconds"); do
    p=$(position)
    echo "  ${i}s: platform at ${p:-?} m"
    if [ -n "$p" ] && python3 -c "import sys; p = $p; sys.exit(not ($cond))"; then return 0; fi
    sleep 1
  done
  return 1
}

echo "waiting for Gazebo"
for _ in $(seq 1 60); do
  gz topic -l 2>/dev/null | grep -q '^/lift/joint_state$' && break
  sleep 1
done
echo "platform at $(position) m at start"
echo "---- subscribers of /lift/cmd_vel ----"
gz topic -i -t /lift/cmd_vel
grep -iE "JointController|lift|error" "$log" | head -20

echo "---- 1. gz topic -> /lift/cmd_vel = 0.5 m/s ----"
for _ in 1 2 3; do gz topic -t /lift/cmd_vel -m gz.msgs.Double -p 'data: 0.5'; sleep 0.5; done
if wait_for "p >= 3.0" 20; then echo "OK: platform reached floor 1"; else echo "FAIL: platform did not reach 3.0 m"; status=1; fi
gz topic -t /lift/cmd_vel -m gz.msgs.Double -p 'data: 0.0'

if command -v ros2 > /dev/null && [ -f "$bridge_config" ]; then
  echo "---- 2. ros2 topic pub (through ros_gz_bridge) -> -0.5 m/s ----"
  ros2 run ros_gz_bridge parameter_bridge --ros-args -p config_file:="$bridge_config" > "$log.bridge" 2>&1 &
  bridge_pid=$!
  sleep 5
  timeout 10 ros2 topic pub --times 5 /lift/cmd_vel std_msgs/msg/Float64 '{data: -0.5}' > /dev/null
  if wait_for "p <= 0.05" 20; then echo "OK: platform back on floor 0"; else echo "FAIL: platform did not come back"; status=1; fi
fi

echo "---- Gazebo log (selected lines) ----"
grep -iE "error|warn|joint|lift" "$log" | grep -v gz_frame_id | tail -20
exit $status
