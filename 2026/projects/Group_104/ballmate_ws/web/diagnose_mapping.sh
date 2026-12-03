#!/usr/bin/env bash
# Run on the laptop, not on TurtleBot. No movement or system changes.
source /opt/ros/jazzy/setup.bash
if [ -f "$HOME/turtlebot3_ws/install/setup.bash" ]; then
    source "$HOME/turtlebot3_ws/install/setup.bash"
fi
export ROS_DOMAIN_ID=104
export TURTLEBOT3_MODEL=burger
export ROS_AUTOMATIC_DISCOVERY_RANGE=SUBNET

printf '\n=== Dashboard ROS health (long-lived node) ===\n'
curl -sS --max-time 5 http://localhost:8000/api/status | python3 -c 'import json,sys; s=json.load(sys.stdin); print(json.dumps({k:s.get(k) for k in ("robot","mapping","map_ready","mapping_issue","rviz_error","ros_health")}, indent=2))' || true
printf '\n=== Local SLAM processes ===\n'
ps -eo pid,stat,args | grep -E '[c]artographer_node|[c]artographer_occupancy_grid_node|[r]viz2' || true
printf '\n=== ROS nodes (5 s discovery) ===\n'
timeout 12s ros2 node list --no-daemon --spin-time 5 || true
printf '\n=== Map endpoints (5 s discovery) ===\n'
timeout 12s ros2 topic info /map -v --no-daemon --spin-time 5 || true
printf '\n=== Last Cartographer log lines ===\n'
tail -n 45 "$(dirname "$0")/logs/mapping.log" 2>/dev/null || true
printf '\n=== Last RViz log lines ===\n'
tail -n 15 "$(dirname "$0")/logs/mapping_rviz.log" 2>/dev/null || true

printf '\n=== Odometry endpoints ===\n'
timeout 12s ros2 topic info /odom -v --no-daemon --spin-time 5 || true
printf '\n=== TF endpoints ===\n'
timeout 12s ros2 topic info /tf -v --no-daemon --spin-time 5 || true
printf '\n=== map to odom (stationary robot) ===\n'
timeout 10s ros2 run tf2_ros tf2_echo map odom || true
printf '\n=== odom to base_footprint (stationary robot) ===\n'
timeout 10s ros2 run tf2_ros tf2_echo odom base_footprint || true
