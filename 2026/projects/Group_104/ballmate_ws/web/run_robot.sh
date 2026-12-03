#!/usr/bin/env bash
set -e
cd "$(dirname "$0")"
ROBOT_IP="${1:-192.168.1.104}"
# Stop old Bringup and laptop SLAM before synchronizing time.
python3 sync_robot_time.py "$ROBOT_IP"
exec ssh -t ubuntu@"$ROBOT_IP" '
    set -e
    source /opt/ros/jazzy/setup.bash
    source ~/turtlebot3_ws/install/setup.bash
    export ROS_DOMAIN_ID=104
    export TURTLEBOT3_MODEL=burger
    export LDS_MODEL=LDS-02
    export ROS_AUTOMATIC_DISCOVERY_RANGE=SUBNET
    unset FASTDDS_BUILTIN_TRANSPORTS
    exec ros2 launch turtlebot3_bringup robot.launch.py use_sim_time:=false
'
