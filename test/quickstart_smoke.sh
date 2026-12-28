#!/bin/bash
# SPDX-License-Identifier: AGPL-3.0-only
# Runs the README quickstart exactly as written, with the ros2 CLI, and
# checks that a String published in domain 11 arrives in domain 22 and a
# Twist goes the other way. Used by CI inside the ROS 2 image.
set -e
demo=$(mktemp -d /tmp/opros2-demo.XXXXXX)
ros2 run offline_protocol_ros2 quickstart --dir "$demo"
source "$demo/env.sh"
pids=()
cleanup() {
  for p in "${pids[@]}"; do kill -INT "$p" 2>/dev/null || true; done
  sleep 2
  echo "--- bridge a ---"; tail -20 "$demo/a.log" || true
  echo "--- bridge b ---"; tail -20 "$demo/b.log" || true
  rm -rf "$demo"
}
trap cleanup EXIT

# The launch file starts the bridge from a good configuration...
set +e
out=$(timeout -s INT 25 ros2 launch offline_protocol_ros2 bridge.launch.py config_file:="$demo/robot_a.yaml" respawn:=false 2>&1)
set -e
echo "$out" | tail -5
grep -q "bridge robot_a up as off1" <<<"$out"
# The same from a ROS parameter file.
printf 'offline_protocol_bridge:\n  ros__parameters:\n    config_file: %s\n' "$demo/robot_a.yaml" > "$demo/params.yaml"
set +e
out=$(timeout -s INT 25 ros2 launch offline_protocol_ros2 bridge_with_params.launch.py params_file:="$demo/params.yaml" respawn:=false 2>&1)
set -e
echo "$out" | tail -3
grep -q "bridge robot_a up as off1" <<<"$out"
# ...and refuses a broken one, or a missing store key, without starting or
# respawning the node.
printf 'bridge: {name: x, state_dir: %s/bad, colour: red}\n' "$demo" > "$demo/bad.yaml"
for case in bad-config no-key; do
  set +e
  if [ "$case" = bad-config ]; then
    out=$(timeout 60 ros2 launch offline_protocol_ros2 bridge.launch.py config_file:="$demo/bad.yaml" 2>&1)
  else
    out=$(env -u OPROS2_DEMO_KEY_A timeout 60 ros2 launch offline_protocol_ros2 bridge.launch.py config_file:="$demo/robot_a.yaml" 2>&1)
  fi
  code=$?
  set -e
  echo "--- launch $case (exit $code) ---"; echo "$out" | tail -3
  test "$code" -ne 0 && test "$code" -ne 124
  grep -q "configuration error" <<<"$out"
  if grep -q "process started" <<<"$out"; then echo "node was started for $case"; exit 1; fi
done

ROS_DOMAIN_ID=11 ros2 run offline_protocol_ros2 bridge --ros-args -p config_file:="$demo/robot_a.yaml" >"$demo/a.log" 2>&1 &
pids+=($!)
ROS_DOMAIN_ID=22 ros2 run offline_protocol_ros2 bridge --ros-args -p config_file:="$demo/robot_b.yaml" >"$demo/b.log" 2>&1 &
pids+=($!)

ROS_DOMAIN_ID=11 ros2 topic pub -r 2 /chatter std_msgs/msg/String "{data: hello from A}" >/dev/null 2>&1 &
pids+=($!)
got=$(ROS_DOMAIN_ID=22 timeout 90 ros2 topic echo --once /robot_a/chatter std_msgs/msg/String)
echo "$got"
grep -q "hello from A" <<<"$got"

ROS_DOMAIN_ID=22 ros2 topic pub -r 10 /cmd_vel geometry_msgs/msg/Twist "{linear: {x: 0.2}}" >/dev/null 2>&1 &
pids+=($!)
got=$(ROS_DOMAIN_ID=11 timeout 60 ros2 topic echo --once /cmd_vel geometry_msgs/msg/Twist)
echo "$got"
grep -q "x: 0.2" <<<"$got"

status=$(ROS_DOMAIN_ID=11 timeout 30 ros2 topic echo --once /offline_protocol_bridge/status std_msgs/msg/String --field data)
grep -q '"link_up": true' <<<"$status"
echo "quickstart smoke test passed"
