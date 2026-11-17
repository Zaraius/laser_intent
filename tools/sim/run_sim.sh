#!/bin/bash
# No-hardware end-to-end check: UDP backend + fake robot (odom->base_link TF + /plan).
# Robot drives at 0.3 m/s for 3 s, then its odom TF stops; /plan stops at 5 s.
# Prints frames/blackouts per 0.5 s. Run from anywhere after sourcing your workspace:
#   tools/sim/run_sim.sh <render_rate_hz> [extra --ros-args params...]
# Uses ROS_DOMAIN_ID=77 on localhost only, so it does not talk to the real robot.
set -u
R=$1; shift
HERE=$(cd "$(dirname "$0")" && pwd)
export ROS_DOMAIN_ID=77 ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST
NODE="$(ros2 pkg prefix laser_projection_ros)/lib/laser_projection_ros/laser_projection_node"
python3 "$HERE/udp_listen.py" 8 &
L=$!
"$NODE" --ros-args --params-file "$HERE/../../laser_projection_ros/calibration/calibration.yaml" \
  -p backend:=udp -p point_spacing:=0.01 -p render_rate_hz:=$R "$@" 2>&1 | sed 's/^/[node] /' &
sleep 1.5
timeout 10 python3 "$HERE/fake_robot.py" 3 5
wait $L
pkill -INT -x laser_projectio  # process name is truncated to 15 chars
sleep 1.5
pgrep -x laser_projectio >/dev/null && echo "NODE DID NOT EXIT ON SIGINT" || echo "node exited on SIGINT"
