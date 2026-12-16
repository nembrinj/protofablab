#!/usr/bin/env bash
# Build both sensor pipelines in one Ubuntu 24.04 / ROS 2 Jazzy environment.
set -eo pipefail

project_root="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")/.." && pwd)"
if [[ ! -f /opt/ros/jazzy/setup.bash ]]; then
    echo 'ROS 2 Jazzy is required. For checks without ROS, run scripts/check_logic.py.' >&2
    exit 2
fi
if [[ -n "${CONDA_PREFIX:-}" ]]; then
    echo 'Deactivate conda first: this build uses Ubuntu system Python and ROS binaries.' >&2
    exit 2
fi
source /opt/ros/jazzy/setup.bash
/usr/bin/python3 -c 'import sys; assert sys.version_info[:2] == (3, 12), "Use Ubuntu 24.04 Python 3.12"'
/usr/bin/python3 -m venv --system-site-packages "$project_root/.venv-ros"
source "$project_root/.venv-ros/bin/activate"
python -m pip install -e "$project_root/walk_analysis_with_camera" colcon-common-extensions
# The camera's default pose model, YOLO11n Pose: PyTorch for the CPU only (no CUDA download).
python -m pip install torch torchvision --index-url https://download.pytorch.org/whl/cpu
python -m pip install "$(grep '^ultralytics' "$project_root/walk_analysis_with_camera/requirements-pose.txt")"
cd "$project_root/ros2_ws"
rosdep install --from-paths src --ignore-src -y
# Use this interpreter even when colcon was already installed by apt.
python "$(command -v colcon)" build --symlink-install
echo 'Build complete. Follow ros2_ws/README.md to source the environment and start a session.'
