#!/usr/bin/env bash
set -e
cd "$(dirname "$0")"

# Prevent two dashboard servers from controlling the same robot.
exec 9>"$HOME/.ballmate_dashboard.lock"
flock -n 9 || { echo "BallMate is already running"; exit 1; }

source /opt/ros/jazzy/setup.bash
source "$HOME/turtlebot3_ws/install/setup.bash"
export ROS_DOMAIN_ID=104
export TURTLEBOT3_MODEL=burger
export ROS_AUTOMATIC_DISCOVERY_RANGE=SUBNET
# Standard DDS worked in the physical tests. Do not inherit the old UDP-only experiment.
unset FASTDDS_BUILTIN_TRANSPORTS

if [ ! -f .venv/bin/activate ]; then
    python3 -m venv --system-site-packages .venv
fi
source .venv/bin/activate

if ! python3 -c 'import fastapi, uvicorn' >/dev/null 2>&1; then
    python3 -m pip install fastapi uvicorn
fi

# ArUco requires OpenCV Contrib; install into this venv only (never system ROS).
# --no-deps preserves the system NumPy 1.26 used by ROS Jazzy.
if ! python3 -c 'import cv2; assert hasattr(cv2, "aruco")' >/dev/null 2>&1; then
    python3 -m pip install --no-deps opencv-contrib-python-headless==4.10.0.84
fi
if ! python3 -c 'import rclpy, cv2, numpy; assert hasattr(cv2, "aruco")' >/dev/null 2>&1; then
    echo 'ROS / OpenCV not available. Check ROS Jazzy and Python venv installation.'
    exit 1
fi

# Remove orphan Cartographer/Nav2 processes from previous runs on this laptop.
python3 cleanup.py

# Never use --reload or --workers: only one ROS controller is allowed.
python3 -m uvicorn app:app --host 127.0.0.1 --port 8000
