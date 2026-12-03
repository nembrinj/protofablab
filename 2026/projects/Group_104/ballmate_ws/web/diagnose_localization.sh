#!/usr/bin/env bash
set -eo pipefail
cd "$(dirname "$0")"
source /opt/ros/jazzy/setup.bash
source "$HOME/turtlebot3_ws/install/setup.bash"
export ROS_DOMAIN_ID=104
export ROS_AUTOMATIC_DISCOVERY_RANGE=SUBNET
unset FASTDDS_BUILTIN_TRANSPORTS
mkdir -p logs
python3 -u diagnose_localization.py --seconds 20 | tee logs/localization_diagnostic.txt
