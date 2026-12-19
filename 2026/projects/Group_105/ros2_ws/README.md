# ROS 2 workspace

The packages of the robot and the laptop. To run a demo with the robot, see [`robot/`](robot/README.md); for how the parts work together, the [architecture](../docs/architecture.md).

- [Packages](#packages)
- [Install](#install)
- [Run a session by hand](#run-a-session-by-hand)
- [Camera](#camera)
- [Record and replay](#record-and-replay)
- [Tests](#tests)
- [Without ROS](#without-ros)

## Packages

| Package | Runs on | What it does |
| --- | --- | --- |
| [`lidar_person_tracker`](src/lidar_person_tracker/README.md) | Robot, or laptop | LiDAR scans → where the walker is, how fast, how many steps |
| [`walker_follower`](src/walker_follower/README.md) | Robot | Drives the robot beside the walker |
| [`drive_guard`](src/drive_guard/README.md) | Robot | Stops the robot when the commands or the scans stop, or before something in the way |
| [`gait_monitor`](src/gait_monitor/README.md) | Laptop | Camera frames → steps |
| [`walk_session`](src/walk_session/README.md) | Laptop | Walks, stops, spoken cues and the numbers of each walk; the launch file of the laptop's side; the RViz views |
| [`session_reporter`](src/session_reporter/README.md) | Laptop | The walks → MQTT |
| [`drive_to_spot`](src/drive_to_spot/README.md) | Laptop | Map of the room, and Nav2 to a named spot |
| [`walk_simulation`](src/walk_simulation/README.md) | Laptop | Gazebo world with a walking person, in place of the robot |
| `gait_interfaces` | Both | The messages between our nodes |
| `walk_analysis` | Laptop | Pose models and the camera's step count, without ROS |

`src/walk_analysis` is a link to [`walk_analysis_with_camera/`](../walk_analysis_with_camera/README.md), so ROS and the notebooks use the same code. Keep the link when copying the project.

## Install

Needs Ubuntu 24.04 with ROS 2 Jazzy, `python3-venv`, and `rosdep` set up (`sudo rosdep init` once, then `rosdep update`). From `2026/projects/Group_105`, with no conda environment active:

```bash
bash scripts/setup_ros.sh
source /opt/ros/jazzy/setup.bash
source .venv-ros/bin/activate
source ros2_ws/install/setup.bash
python -m walk_analysis download-model --model yolo11n
```

The script makes the Python environment `.venv-ros` on top of ROS's own packages, installs the pose model's libraries there (PyTorch for the CPU, Ultralytics) and the ROS packages with `rosdep`, and builds everything. The three `source` lines are needed in each new terminal.

To build again later, use this environment: `python "$(command -v colcon)" build --symlink-install` in `ros2_ws`. After a plain `colcon build`, `gait_monitor` starts but processes no images (`No module named 'ultralytics'`).

Without the camera, the ROS tools alone are enough:

```bash
cd ros2_ws
rosdep install --from-paths src --ignore-src -y
colcon build --symlink-install
source install/setup.bash
```

`rosdep` also installs Nav2, Cartographer and Gazebo, for `drive_to_spot` and `walk_simulation`; on a computer that runs neither, they can be left out.

After a change of a `.msg` file, build all packages again, on the robot too: both computers need the same messages.

## Run a session by hand

[`demo.sh`](robot/README.md) does all of this with one command when the robot drives. By hand, with the robot parked beside the path, `turtlebot3_bringup` running on it, the same `ROS_DOMAIN_ID` on both computers and their clocks less than 1 s apart:

```bash
docker compose -f dashboard/docker-compose.yml up -d     # the dashboard, http://localhost:3000
ros2 launch walk_session session.launch.py rviz:=true    # LiDAR only
```

With the camera, from `Group_105`:

```bash
ros2 launch walk_session session.launch.py rviz:=true \
  with_camera:=true model_dir:="$(pwd)/walk_analysis_with_camera/models"
```

| Argument | When |
| --- | --- |
| `facing_angle_rad:=1.5708` | The path is on the robot's left; `-1.5708` on its right. By default in front of it |
| `start_camera:=true camera_device:=/dev/video0` | The webcam is plugged into the laptop, not into the robot |
| `require_camera:=true` | Pause the session, and say so, when the frames or the legs are gone. By default the LiDAR goes on alone |
| `zone_half_length_m:=1.5 zone_edge_m:=1.2` | Measure only the part of the path the camera sees (here 3 m), with the robot parked |
| `broker_host:=<IP>` | The dashboard runs on another computer |

`ros2 launch walk_session session.launch.py --show-args` lists all of them.

To find the two zone values: tick **Camera** in RViz, walk slowly along the path, and read your position in the tracker's panel where your legs, hips to ankles, leave the picture. `zone_half_length_m` is the smaller of the two sides, `zone_edge_m` about 0.3 m less.

## Camera

On the robot, `demo.sh` starts the camera with the settings in [`robot/camera.yaml`](robot/camera.yaml). By hand, on the robot, which needs `usb_cam` and `image_transport_plugins`:

```bash
ros2 run usb_cam usb_cam_node_exe --ros-args -r __ns:=/camera -r __node:=usb_cam \
  --params-file ~/group105_ws/robot/camera.yaml
```

If the camera is not `/dev/video0` (`v4l2-ctl --list-devices`), add `-p video_device:=...`. Then check on the laptop:

| Check | Must be |
| --- | --- |
| `ros2 topic hz /camera/image_raw/compressed` | About 10 per second. Nothing, although `ping` reaches the robot: see [`walker_follower`](src/walker_follower/README.md#run) |
| `ros2 topic delay /scan` | Under 1 s. `gait_monitor` drops frames more than 2 s (`camera_timeout_s`) off the laptop's clock, so set the robot's clock: `sudo date -s '<n> seconds'` there |

To see the picture, tick **Camera** in RViz. In `rqt_image_view`, pick `/camera/image_raw/compressed` in the list: the uncompressed `/camera/image_raw` is about 14 MB/s. Each viewer takes its own copy of the frames over the Wi-Fi; close it if frames drop.

### How the camera's count becomes part of a walk

The LiDAR decides when a walk starts and ends. `walk_session` then adds up what the camera saw in that time:

| Question | Rule |
| --- | --- |
| When did the camera see the legs? | At least one ankle in the picture, with a good enough score (`ankle_spread`: both knees and both ankles); gaps up to 0.25 s are bridged |
| Coverage | The part of the walk in which the camera saw the legs |
| Camera steps | Every step it counted from the start of the walk to its end |
| Camera steps per minute | Per minute of the LiDAR's walking time, times the coverage |
| Is the count used? (`camera_valid`) | Coverage of at least 50 % (`camera_min_coverage`), and the same model from the start of the walk to its end |
| Which steps belong to the walk? | By the time of the frame, not of its arrival. The session waits 1 s (`camera_wait_s`) after a walk for late frames |
| No count | Left out of the message to the dashboard, not sent as zero |

`camera_valid` does not notice skipped frames: with every second one judged, the coverage can still be 100 %, while `foot_motion` misses most steps ([ADR 12](../docs/decisions/0012-the-camera-counts-steps-by-foot-motion.md)). It says nothing about the LiDAR's numbers either; those have their own flag, `measured`.

## Record and replay

`demo.sh` records each demo, and `demo.sh --replay <name>` plays it again ([robot README](robot/README.md#replay)). By hand, with the robot's clock set, as above:

```bash
ros2 bag record -o <name> /scan /odom /camera/image_raw/compressed
```

Replay it through the whole session, with nothing else on the `ROS_DOMAIN_ID`:

```bash
ros2 launch walk_session session.launch.py use_sim_time:=true \
  with_camera:=true model_dir:="$(pwd)/walk_analysis_with_camera/models"
ros2 bag play <name> --clock    # in a second terminal
```

The LiDAR gives the same walks as when recorded. The camera's count can differ by several steps: `gait_monitor` skips frames while it is busy, and `foot_motion` then misses steps.

## Tests

From `ros2_ws`, in a terminal set up as above:

```bash
colcon test
colcon test-result --verbose
```

This also runs the lint (`flake8`, `pep257`). `colcon test` names `walk_analysis` as failed, because its tests are in `walk_analysis_with_camera/tests`, where it does not look: run them with the script below. If `pytest` fails with a plugin error, or `import mediapipe` with a `numpy` error, a newer one from `pip --user` is in the way: `export PYTHONNOUSERSITE=1`.

What only the real robot can show is in the manual tests of the package READMEs, written for one person alone ([ADR 8](../docs/decisions/0008-one-person-runs-it-alone.md)).

## Without ROS

The logic of every node is in modules without ROS. From `Group_105`, with Python, NumPy, PyYAML and pytest:

```bash
python scripts/check_logic.py      # all logic tests; skips those whose libraries are missing
python scripts/demo_combined.py    # made-up LiDAR and camera data → the JSON message of one walk
```

The older step rule (`ankle_spread`) on a webcam or a video, with the pose model's libraries installed:

```bash
python -m walk_analysis.live --source /absolute/path/to/walk.mp4 \
  --model yolo11n --model-dir /absolute/path/to/models --output steps.jsonl    # --source 0: the webcam
```
