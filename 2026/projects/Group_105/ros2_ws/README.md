# Run camera and LiDAR together

For a parked test, the TurtleBot publishes LiDAR, odometry, and compressed
images from its USB camera. The Ubuntu 24.04 processing computer runs MediaPipe,
the LiDAR tracker, and Grafana. A VM can receive the sensor topics through SSH
when it reaches the robot over NAT. The same launch also supports a USB camera
plugged directly into the processing computer.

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
│   └── session_reporter/         # walk results → MQTT
├── dashboard/                    # Mosquitto, Telegraf, InfluxDB, Grafana
└── scripts/                      # setup, SSH sensor relay, logic checks and demo
```

The relative symlink exposes the same `walk_analysis` library to colcon without
duplicating source. Keep the whole `Group_105` directory when copying the project,
preserving symlinks. Build from `ros2_ws`, not the repository root. Colcon's
[recursive discovery follows symlinks](https://github.com/colcon/colcon-recursive-crawl/blob/master/colcon_recursive_crawl/package_discovery/recursive_crawl.py).

## Prepare the processing computer while it has internet

On Ubuntu 24.04, install ROS 2 Jazzy and make sure
`/opt/ros/jazzy/setup.bash` exists. Use the system Python 3.12 and deactivate
Conda before building.
[ROS 2 Jazzy installation instructions](https://docs.ros.org/en/jazzy/Installation/Ubuntu-Install-Debs.html)

For a fresh Ubuntu VM, install these prerequisites:

```bash
sudo apt update
sudo apt install python3.12-venv python3-rosdep build-essential cmake docker.io docker-compose-v2
sudo systemctl enable --now docker
```

Run `sudo rosdep init` once if rosdep has no sources, then run `rosdep update`
as your regular user. From the repository root, build the workspace and cache
the model and dashboard images before switching to robot Wi‑Fi:

```bash
cd 2026/projects/Group_105
bash scripts/setup_ros.sh &&
  source /opt/ros/jazzy/setup.bash &&
  source .venv-ros/bin/activate &&
  source ros2_ws/install/setup.bash &&
  python -m walk_analysis download-model --model yolov8n \
    --output-dir "$PWD/walk_analysis_with_camera/models"
sudo docker compose -f dashboard/docker-compose.yml pull
```

The setup script creates `.venv-ros` with access to ROS system packages and
builds the workspace through Colcon. Before disconnecting from the internet,
check that the build finished and the model is at
`walk_analysis_with_camera/models/pose_landmarker_lite.task`. For the optional
notebooks, plots, and video downloaders, use the activated environment:

```bash
python -m pip install -e 'walk_analysis_with_camera[experiment]'
```

After changing a `.msg` file, rebuild **all** packages with this environment's
`colcon build --symlink-install` from `ros2_ws` and source its `install/setup.bash`
again. Every computer using these custom messages needs the same definitions.

## Run on the lab robot and Ubuntu VM

The commands below use `ubuntu@192.168.1.105` and ROS domain `105`. Use the lab
robot's assigned address and domain in all terminals. Keep the robot parked
with the USB camera connected. The robot uses its existing ROS Jazzy, TurtleBot
bringup, `usb_cam`, and `image_transport_plugins` installations. To check the
camera packages on the robot, source Jazzy and run `ros2 pkg prefix usb_cam`
and `ros2 pkg prefix compressed_image_transport`. If either package is missing,
install `ros-jazzy-usb-cam` and `ros-jazzy-image-transport-plugins` on the robot
before the offline session.

### 1. Connect to the robot and start Grafana

Connect the host to robot Wi‑Fi. In VMware Fusion, use **Share with my Mac**
with the SSH relay in step 4. Start Grafana from `Group_105` in **Ubuntu**:

```bash
sudo docker compose -f dashboard/docker-compose.yml up -d --pull never
sudo docker compose -f dashboard/docker-compose.yml ps
scp ros2_ws/src/gait_monitor/config/params.yaml ubuntu@192.168.1.105:~/gait-camera.yaml
```

Check that all four containers are running and open <http://localhost:3000>
in the VM browser. Keep the dashboard running during the session.

### 2. Start the LiDAR and odometry on the robot

Open a VM terminal and run `ssh ubuntu@192.168.1.105`. In that **robot shell**:

```bash
source /opt/ros/jazzy/setup.bash
source ~/turtlebot3_ws/install/setup.bash
export ROS_DOMAIN_ID=105 ROS_AUTOMATIC_DISCOVERY_RANGE=SUBNET
export TURTLEBOT3_MODEL=burger
ros2 launch turtlebot3_bringup robot.launch.py
```

Keep this terminal open. If bringup is already publishing `/scan` and
`/odom` on the assigned domain, use that process. If the robot uses a
different bringup filename, list the installed launch files with
`ls "$(ros2 pkg prefix --share turtlebot3_bringup)/launch"`.

### 3. Start the USB camera on the robot

Open a second VM terminal and run `ssh ubuntu@192.168.1.105`. In that **robot
shell**, stop any other process using the camera and run:

```bash
source /opt/ros/jazzy/setup.bash
export ROS_DOMAIN_ID=105 ROS_AUTOMATIC_DISCOVERY_RANGE=SUBNET
ros2 run usb_cam usb_cam_node_exe --ros-args \
  -r __ns:=/camera -r __node:=usb_cam \
  --params-file "$HOME/gait-camera.yaml" -p video_device:=/dev/video0
```

Keep the camera terminal open. Use `v4l2-ctl --list-devices` to identify the USB
camera's capture device if it differs from `/dev/video0`. Set
`video_device` accordingly. The driver publishes `/camera/image_raw/compressed`.

### 4. Relay the sensors through SSH

Open a third terminal **on the VM** and run this from `Group_105`:

```bash
source /opt/ros/jazzy/setup.bash
export ROS_DOMAIN_ID=105 ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST
ssh -T ubuntu@192.168.1.105 \
  'source /opt/ros/jazzy/setup.bash && ROS_DOMAIN_ID=105 /usr/bin/python3 - send' \
  < scripts/relay_ros_sensors.py | python3 scripts/relay_ros_sensors.py receive
```

Enter the SSH password when prompted and leave that terminal open. Look for
`Receiving /scan`, `Receiving /odom`, and
`Receiving /camera/image_raw/compressed` in its output. The relay uses the
robot's system ROS Python and estimates the clock offset at startup. It applies
the same shift to every sensor timestamp. Restart the relay after a clock change.

For direct ROS networking, verify that the robot's topics reach the VM on the
assigned domain using `SUBNET` discovery, then skip the SSH relay. Synchronize
the robot and VM clocks and use `SUBNET` in the analysis terminal in step 5.

### 5. Start analysis and check the results on the VM

Open a fourth terminal **on the VM** and run this from `Group_105`.
Use `LOCALHOST` for the relay workflow:

```bash
source /opt/ros/jazzy/setup.bash
source .venv-ros/bin/activate
source ros2_ws/install/setup.bash
export ROS_DOMAIN_ID=105 ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST

ros2 topic echo /scan sensor_msgs/msg/LaserScan \
  --once --timeout 8 --qos-profile sensor_data --field header
ros2 topic echo /camera/image_raw/compressed sensor_msgs/msg/CompressedImage \
  --once --timeout 8 --qos-profile sensor_data --field header
```

Wait for a header from each topic. Clear the walking path and start the
analysis in the same terminal:

```bash
ros2 launch walk_session session.launch.py \
  with_camera:=true start_camera:=false camera_preview:=true \
  model_dir:="$PWD/walk_analysis_with_camera/models" \
  broker_host:=localhost speak_on_laptop:=false
```

To start from Grafana, add `dashboard_start:=true` to this launch. Open the
dashboard in the VM and click **Start measurement** before the walk. The
camera preview can run while the analysis waits. **Live steps and cadence**
shows provisional values as the walker moves, with completed walks saved as
usual. Follow the [dashboard instructions](../dashboard/README.md#start-measurement-from-grafana).

Look for `Empty room learned` and a connection to the MQTT broker. Aim both
sensors at the same walking line and keep the walker in the camera frame from
head to feet. Walk across the shared view, then turn and walk back. In the VM
browser, open **Live camera skeleton** in Grafana or open
<http://127.0.0.1:8766/live.mjpg> directly. Select patient **p01** and the
newest session in Grafana for the completed walk's LiDAR and camera results.
Refresh the page if the new session is missing from the menu.

For live status, run `ros2 topic echo /person/state` for LiDAR or
`ros2 topic echo /gait/health` for the camera in another sourced VM terminal
using the same domain and discovery range. If the preview is blank, check that
the relay has logged a camera message and that the VM's camera topic check
prints a header. Check the launch terminal for `Stale camera timestamp` if
headers arrive. If Grafana has no new walk, inspect
`ros2 topic echo /session/walk_summary` while repeating the walk.

The LiDAR watches a 5 m path by default. Match the tracked path to the camera
view with `zone_half_length_m:=1.5 zone_edge_m:=1.2` for an example 3 m zone.
Keep `zone_edge_m` inside the observed zone and use `facing_angle_rad:=...` to
align the LiDAR with the path. For a directly connected ROS camera using another
topic name, pass `image_topic:=...` to the launch.

### Use a webcam plugged into the processing computer

With the analysis environment sourced and the LiDAR inputs available, start the
camera driver and analysis together from `Group_105`:

```bash
ros2 launch walk_session session.launch.py \
  with_camera:=true start_camera:=true camera_preview:=true \
  model_dir:="$PWD/walk_analysis_with_camera/models" \
  camera_device:=/dev/video0
```

The original LiDAR-only launch still works with `with_camera:=false` (the default).
For observation and comparison, camera loss leaves LiDAR running and marks the
camera measurement invalid. Set `require_camera:=true` to pause the session when
frames or usable legs disappear: the unfinished walk is dropped, a pause cue is
spoken once, and a fresh walk starts when tracking returns. For recordings, add
`use_sim_time:=true` and replay the bag with `ros2 bag play BAG --clock`.

## Camera measurement semantics

- `/gait/steps` contains one event per step (algorithm `ankle_spread_v2`), stamped
  when the feet were furthest apart, with a unique `(run_id, event_id)`. Seen from
  the side, the ankles open wide as a foot lands and pass each other mid-swing.
  A step is counted when the spread, divided by the walker's leg length in the
  image, opens to at least `spread_open` (0.18) by at least `min_rise` (0.10) and
  then closes again. These values count small patient steps from about 0.2 m
  (0.9 m leg); for healthy walkers only, 0.25 and 0.15 reject more jitter. This works at any distance from the camera and ignores a
  left/right ankle swap by the model. A stride already open when tracking starts
  is not counted; a stride open when the walker leaves the image is counted.
  **Place the camera beside the walking line.** Walking towards or away from the
  camera keeps the ankles at the same x position and counts no steps.
- Step counting needs about 10 processed frames per second. `yolo_image_size: 480`
  gives about 19 fps on the VM, against about 11 fps at 640. Check with
  `ros2 topic hz /gait/state` during a walk.
- `/gait/state` carries acquisition time, model, algorithm, leg quality, candidate
  count, and rolling cadence. Both knees and ankles must be inside the image and
  meet the configured native score threshold. Full-body framing is the baseline;
  legs-only framing still needs real recordings for validation.
- `/gait/health` distinguishes no pose, unusable legs, processing errors, stale
  timestamps, and stream/processing timeout. Inference runs on a separate worker;
  waiting input is replaced with the latest frame, while completed events are kept.
- A frame's acquisition time must be within `camera_timeout_s` of the ROS clock.
  Small reordering and duplicate frames are ignored. A backward jump of at least
  one second recreates the model and starts a new count epoch; a walk spanning
  multiple epochs is invalid for camera comparison.
- The session waits `camera_wait_s` (default 1 s) after noticing a completed walk,
  then counts camera events in its `(count_from_s, end_time_s]` interval,
  excluding LiDAR standing intervals. Very late events are not added retroactively.
- The LiDAR needs some time to measure a speed, so the first step of a walk comes
  before the walk is noticed. `count_from_s` is up to `step_lead_s` (0.8 s) before
  `start_time_s`, never before the end of the previous walk. LiDAR steps and moving
  time use the same lead, so a walk of three or four steps keeps its first step.
- Camera cadence is `60 * (steps - 1) / (time of last step - time of first step)`,
  from the step times. LiDAR cadence still divides its steps by the moving time.
  Coverage is the fraction of the moving time with usable camera legs, bridging at most
  0.25 s between frames. Default minimum coverage is 90%; counts over missing
  intervals are not extrapolated. Add `camera_min_coverage:=1.0` to the combined
  launch when full coverage is required. Model/run changes invalidate comparison.
- `camera_valid` is separate from the existing LiDAR `measured` flag. Unavailable
  camera steps/cadence are omitted from MQTT, rather than represented as zero.
  LiDAR remains the source for session boundaries, stops, speed, and the original
  dashboard metrics. Raw camera events remain available independently.

Thresholds live in package `config/params.yaml` files and can be tuned using
recorded test walks. For a driving test, see the
[`walker_follower`](src/walker_follower/README.md) and
[`drive_guard`](src/drive_guard/README.md) setup and validation steps.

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
