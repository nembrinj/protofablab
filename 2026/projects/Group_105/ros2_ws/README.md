# Run camera and LiDAR together

All processing nodes run in one Python environment on one Ubuntu 24.04 computer
with ROS 2 Jazzy. The TurtleBot supplies `/scan` and `/odom`; the camera may be
plugged into that computer or streamed from the robot on the same ROS domain.
No browser, notebook server, HTTP camera server, or second analysis environment
is needed for the integrated runtime.

## Source structure

```text
Group_105/
├── walk_analysis_with_camera/     # canonical shared library and original notebooks
│   └── src/walk_analysis/
│       ├── pose_models.py        # existing inference adapters
│       ├── streaming.py          # causal candidate detection, no ROS/ML imports
│       └── live.py               # webcam/video → JSON without ROS
├── ros2_ws/src/
│   ├── walk_analysis -> ../../walk_analysis_with_camera
│   ├── gait_interfaces/          # shared camera, LiDAR and walk messages
│   ├── gait_monitor/             # compressed frames → camera measurements
│   ├── lidar_person_tracker/     # scans/odometry → walker measurements
│   ├── walk_session/             # walk boundaries and sensor comparison
│   ├── session_reporter/         # walk results → MQTT
│   ├── walker_follower/          # drives the robot beside the walker
│   ├── drive_guard/              # on the robot: stops it when commands stop
│   ├── drive_to_spot/            # map of the room, Nav2 to a named spot
│   └── walk_simulation/          # Gazebo world with a walking person
├── dashboard/                    # Mosquitto, Telegraf, InfluxDB, Grafana
└── scripts/                      # setup, logic checks and synthetic demo
```

The relative symlink exposes the same `walk_analysis` library to colcon without
duplicating source. Keep the whole `Group_105` directory when copying the project,
preserving symlinks. Build from `ros2_ws`, not the repository root. Colcon's
[recursive discovery follows symlinks](https://github.com/colcon/colcon-recursive-crawl/blob/master/colcon_recursive_crawl/package_discovery/recursive_crawl.py).

## Build once on the ROS computer

Start in `2026/projects/Group_105`. Use the ROS installation's system Python;
deactivate conda before building. Install `python3-venv` if it is missing, and
initialize/update rosdep if needed.

```bash
bash scripts/setup_ros.sh
source /opt/ros/jazzy/setup.bash
source .venv-ros/bin/activate
source ros2_ws/install/setup.bash
python -m walk_analysis download-model --model yolo11n
```

The setup script creates `.venv-ros` with access to ROS system packages, installs
the shared library's runtime dependencies, PyTorch for the CPU, Ultralytics (for
the default pose model, YOLO11n Pose) and colcon there, installs ROS
dependencies with rosdep, and builds all packages together. For the optional
notebooks, plots, and video downloaders:

```bash
python -m pip install -e 'walk_analysis_with_camera[experiment]'
```

After changing a `.msg` file, rebuild **all** packages with this environment's
`colcon build --symlink-install` from `ros2_ws` and source its `install/setup.bash`
again. Every computer using these custom messages needs the same definitions.

## Start on one processing computer

Keep the robot parked for this integration. Run TurtleBot bringup on the robot,
and set the same `ROS_DOMAIN_ID` on the robot and processing computer. Synchronize
their clocks. In each new terminal source ROS, `.venv-ros`, and the workspace as
above. Start the existing dashboard from `Group_105`:

```bash
docker compose -f dashboard/docker-compose.yml up -d
```

For a webcam plugged into the processing computer, this single launch starts its
driver, pose/step processing, LiDAR tracker, session, reporter and laptop speech:

```bash
ros2 launch walk_session session.launch.py \
  with_camera:=true start_camera:=true \
  model_dir:="$(pwd)/walk_analysis_with_camera/models" \
  camera_device:=/dev/video0
```

Run that command from `Group_105` so the example model path resolves correctly,
or provide an absolute model directory. Open Grafana at <http://localhost:3000>.
The walk table includes camera counts, cadence, validity, and moving-time coverage;
an additional chart compares camera and LiDAR cadence on valid walks.

Aim both sensors at the same walking line with one volunteer. A walk's camera
count is valid only when the camera saw the legs for 90 % of the time the LiDAR
saw the walker moving. By default the LiDAR watches 5 m of the path, more than
the camera sees, and then no walk is valid. To fit the LiDAR's zone to the
camera: start with `rviz:=true`, tick **Camera**, walk slowly along the path, and
on each side read your position in the tracker's panel where your legs, hips to
ankles, leave the picture. Set `zone_half_length_m` to the smaller of the two,
and `zone_edge_m` about 0.3 m less, so that walking out of the zone is not taken
for losing the walker in the middle: for example
`zone_half_length_m:=1.5 zone_edge_m:=1.2` for a 3 m view. Then start the
session again with them. With the path at the robot's side, add
`facing_angle_rad:=1.5708` (left) or `-1.5708` (right). Omitted, these keep their
defaults.

The original LiDAR-only launch still works with `with_camera:=false` (the default).
For observation and comparison, camera loss leaves LiDAR running and marks the
camera measurement invalid. Set `require_camera:=true` to pause the session when
frames or usable legs disappear: the unfinished walk is dropped, a pause cue is
spoken once, and a fresh walk starts when tracking returns.

### Camera on the robot

The camera is plugged into the robot, `usb_cam` there sends the frames, and the
laptop processes them. The robot needs `usb_cam` and `image_transport_plugins`
(`ros2 pkg prefix usb_cam`, `ros2 pkg prefix compressed_image_transport`).
[`demo.sh`](robot/README.md) starts the camera on the robot with the settings in
`robot/camera.yaml`: 10 frames per second at JPEG quality 70, about 0.25 MB/s over
the Wi-Fi. By hand, on the robot, next to the bringup (`v4l2-ctl --list-devices`
if the camera is not `/dev/video0`; then add `-p video_device:=...`):

```bash
ros2 run usb_cam usb_cam_node_exe --ros-args -r __ns:=/camera -r __node:=usb_cam \
  --params-file ~/group105_ws/robot/camera.yaml
```

On the laptop, before starting the session:

| Check | Must be |
| --- | --- |
| `ros2 topic hz /camera/image_raw/compressed` | About 10 per second. Nothing at all although `ping` reaches the robot: [Run](src/walker_follower/README.md#run) in the `walker_follower` README |
| `ros2 topic delay /scan` | Under 1 s. `gait_monitor` drops frames more than `camera_timeout_s` (2 s) off the laptop's clock: set the robot's clock (`sudo date -s '<n> seconds'` on the robot) |

Then the launch above with `start_camera:=false`. Override `image_topic:=...` if
the robot uses another topic name. Stop the experimental HTTP camera server
before starting a ROS driver on that device.

### Watch the camera

Add `rviz:=true` to the launch and tick **Camera** in RViz's Displays: the frames
appear in a panel next to the LiDAR view. Or run
`ros2 run rqt_image_view rqt_image_view` and pick `/camera/image_raw/compressed`
in its list; given on the command line, that topic is opened as a raw image and
stays grey. Not `/camera/image_raw`: that one is uncompressed, about 14 MB per
second over the Wi-Fi. Each viewer gets its own copy of the frames over the
Wi-Fi: close it if frames start to drop.

### Record and replay

`demo.sh` records on the robot, copies the recording to the laptop at the end,
deletes it on the robot, and makes the camera's video in the recording's folder
([robot README](robot/README.md)); `demo.sh --replay <name>` plays it again as
the demo ran ([Replay](robot/README.md#replay)). By hand: set the robot's clock first (table
above): on replay, `gait_monitor` compares each frame's time with the recording's
clock, and drops the frames of a recording made with a wrong clock. On the laptop:

```bash
ros2 bag record -o <name> /scan /odom /camera/image_raw/compressed
```

With the camera, a recording takes about 1 MB per second (test frames). Replay it
through the whole session, with nothing else on the ROS domain:

```bash
ros2 launch walk_session session.launch.py use_sim_time:=true \
  with_camera:=true start_camera:=false \
  model_dir:="$(pwd)/walk_analysis_with_camera/models"
ros2 bag play <name> --clock    # in a second terminal
```

The LiDAR gives the same walks as when recorded. The camera count can differ by
about a step, because `gait_monitor` skips frames while it is busy.

## Camera measurement semantics

- `/gait/steps` contains one event per step, stamped at the frame where the feet
  were furthest apart, with a unique `(run_id, event_id)`. How the steps are
  found: [`gait_monitor` README](src/gait_monitor/README.md#how-it-counts-steps).
- `/gait/state` carries acquisition time, model, algorithm, leg quality, candidate
  count, and rolling cadence. Both knees and ankles must be inside the image and
  meet the configured native score threshold. The camera on the robot sees the
  walker from the hips down; YOLO finds the legs there ([ADR 11](../docs/decisions/0011-the-camera-finds-the-legs-with-yolo.md)).
- `/gait/health` distinguishes no pose, unusable legs, processing errors, stale
  timestamps, and stream/processing timeout. Inference runs on a separate worker;
  waiting input is replaced with the latest frame, while completed events are kept.
- A frame's acquisition time must be within `camera_timeout_s` of the ROS clock.
  Small reordering and duplicate frames are ignored. A backward jump of at least
  one second recreates the model and starts a new count epoch; a walk spanning
  multiple epochs is invalid for camera comparison.
- The session waits `camera_wait_s` (default 1 s) after noticing a completed walk,
  then counts camera events in its exact `(start_time_s, end_time_s]` interval,
  excluding LiDAR standing intervals. Very late events are not added retroactively.
- Camera cadence divides by the same moving duration as LiDAR cadence. Coverage
  is the fraction of that moving time with usable camera legs, bridging at most
  0.25 s between frames. Default minimum coverage is 90%; counts over missing
  intervals are not extrapolated. Add `camera_min_coverage:=1.0` to the combined
  launch when full coverage is required. Model/run changes invalidate comparison.
- `camera_valid` is separate from the existing LiDAR `measured` flag. Unavailable
  camera steps/cadence are omitted from MQTT, rather than represented as zero.
  LiDAR remains the source for session boundaries, stops, speed, and the original
  dashboard metrics. Raw camera events remain available independently.

Thresholds live in package `config/params.yaml` files. They are initial values,
not calibration results. For driving beside the walker, see the
[`walker_follower`](src/walker_follower/README.md) and
[`drive_guard`](src/drive_guard/README.md) READMEs.

## Check without ROS on this computer

From `Group_105`, use a conda environment with NumPy and pytest:

```bash
python scripts/check_logic.py
python scripts/demo_combined.py
```

The demo runs both measurement streams, the real session aggregation, and the
MQTT serializer with synthetic input; it prints one walk JSON payload without
connecting to a broker. It is a wiring check, not a sensor accuracy benchmark.
The logic runner explicitly skips model/decoder tests if their native packages
are unavailable. ROS adapters, generated messages, and DDS still need the ROS
computer for validation.

For actual webcam/video inference in a Python environment with the shared
library's runtime dependencies installed:

```bash
python -m walk_analysis.live --source 0 --model lite \
  --model-dir /absolute/path/to/models --output live.jsonl
python -m walk_analysis.live --source /absolute/path/to/walk.mp4 \
  --model-dir /absolute/path/to/models --output replay.jsonl
```

Each JSON line contains frame quality and new confirmed events. Video timestamps
use frame index/FPS; live webcam times are measured just after capture. The ROS
path uses the camera driver's acquisition header instead. Ctrl+C closes capture
and the model. JSON unknown values are `null`.

## Validate with ROS and hardware

Build and run `colcon test` / `colcon test-result --verbose` on Ubuntu. Confirm
compatible camera QoS with `ros2 topic info -v /camera/image_raw/compressed`,
inspect `/gait/state` and `/gait/steps`, and do a parked walk with a manual count.
Unplug the camera and verify invalid camera results or the configured pause;
restart it and verify recovery. Replay synchronized camera, scan and odometry
topics using simulation time, including a bag loop. Confirm a walk reaches both
the existing and the new camera panels in Grafana.
