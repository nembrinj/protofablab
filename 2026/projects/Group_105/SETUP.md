# Setup and run from scratch

This guide starts from a new, empty Ubuntu VM and ends with the live camera
skeleton, step counting and cadence in Grafana.

**Hardware:** the TurtleBot3 Burger with its USB camera on the side mount,
parked beside the walking line. **Processing computer:** an Ubuntu 24.04 VM,
for example in VMware Fusion on a Mac.

The robot's Wi-Fi has no internet. Do **parts 1–3 with internet**. Parts 4–6
work offline, on the robot's Wi-Fi.

| Where | What runs there |
| --- | --- |
| Robot | LiDAR, odometry, USB camera |
| VM | Pose model (YOLOv8n), step counting, walk session, Grafana dashboard |

---

## Part 1: Prepare the VM (once, with internet)

### 1.1 Create the VM

- Ubuntu **24.04** Desktop, at least 4 CPU cores, 8 GB RAM, 40 GB disk.
- VMware network: **Share with my Mac** (NAT). The VM reaches the robot through
  the Mac, whatever Wi-Fi the Mac is on.

### 1.2 Install ROS 2 Jazzy

Open a terminal in the VM:

```bash
sudo apt update && sudo apt install -y software-properties-common curl
sudo add-apt-repository -y universe
export ROS_APT_SOURCE_VERSION=$(curl -s https://api.github.com/repos/ros-infrastructure/ros-apt-source/releases/latest | grep -F "tag_name" | awk -F\" '{print $4}')
curl -L -o /tmp/ros2-apt-source.deb "https://github.com/ros-infrastructure/ros-apt-source/releases/download/${ROS_APT_SOURCE_VERSION}/ros2-apt-source_${ROS_APT_SOURCE_VERSION}.$(. /etc/os-release && echo $VERSION_CODENAME)_all.deb"
sudo dpkg -i /tmp/ros2-apt-source.deb
sudo apt update && sudo apt install -y ros-jazzy-desktop ros-dev-tools
```

Check: `ls /opt/ros/jazzy/setup.bash` prints the path.
([Official instructions](https://docs.ros.org/en/jazzy/Installation/Ubuntu-Install-Debs.html))

### 1.3 Install the other tools

```bash
sudo apt install -y git python3.12-venv python3-rosdep build-essential cmake \
  docker.io docker-compose-v2 openssh-client
sudo systemctl enable --now docker
sudo rosdep init        # an error "already exists" is fine
rosdep update
```

Do not use Conda. If a Conda environment is active, run `conda deactivate`.

---

## Part 2: Get and build the project (once, with internet)

### 2.1 Get the code

```bash
cd ~/Desktop
git clone https://github.com/nembrinj/protofablab.git
cd protofablab/2026/projects/Group_105
```

All following commands run from this `Group_105` folder.

### 2.2 Build everything and download the models

```bash
bash scripts/setup_ros.sh
```

This takes 10–20 minutes. It asks for your password once (for `rosdep`). It:

- creates the Python environment `.venv-ros`, with access to ROS
- installs the analysis library, CPU-only PyTorch and Ultralytics (YOLO)
- installs the ROS dependencies and builds the workspace in `ros2_ws`
- downloads the pose models into `walk_analysis_with_camera/models/`

It ends with `Build complete`.

### 2.3 Download the dashboard

```bash
sudo docker compose -f dashboard/docker-compose.yml pull
```

### 2.4 Check that everything for offline use is there

```bash
ls walk_analysis_with_camera/models/          # yolov8n-pose.pt and pose_landmarker_lite.task
ls ros2_ws/install/walk_session                # exists
sudo docker images | grep -E "grafana|influxdb|telegraf|mosquitto"   # four lines
```

---

## Part 3: Prepare the robot (once, with internet on the robot)

Log in to the robot (`ssh ubuntu@<robot-ip>`) and check that the camera
driver and image compression are installed:

```bash
source /opt/ros/jazzy/setup.bash
ros2 pkg prefix usb_cam && ros2 pkg prefix compressed_image_transport
```

If one of them is missing:
`sudo apt install ros-jazzy-usb-cam ros-jazzy-image-transport-plugins`.

The commands below use the robot address `192.168.1.105` and ROS domain `105`.
**Replace the address everywhere if your robot has another one.**

---

## Part 4: Start a session (every time, offline)

### 4.1 Before switching the Wi-Fi: start the dashboard (VM)

```bash
cd ~/Desktop/protofablab/2026/projects/Group_105
sudo docker compose -f dashboard/docker-compose.yml up -d --pull never
sudo docker compose -f dashboard/docker-compose.yml ps     # four containers "running"
```

The dashboard keeps running in the background, also after switching the Wi-Fi.

### 4.2 Switch the Mac to the robot's Wi-Fi

Check from the VM: `ping -c 2 192.168.1.105`.

### 4.3 Open six terminals

Keep every terminal open. Use a **new** terminal for checks; never press
Ctrl+C in a running one unless a step says so.

**Terminal 1 (VM): clean up and copy the camera settings**

```bash
pkill -f relay_ros_sensors; pkill -f "ros2 launch walk_session"; pkill -f monitor_node
pkill -f session_node; pkill -f tracker_node; pkill -f reporter_node
sleep 2; ss -ltn | grep -E "8766|8767" || echo "ports free"
cd ~/Desktop/protofablab/2026/projects/Group_105
scp ros2_ws/src/gait_monitor/config/params.yaml ubuntu@192.168.1.105:~/gait-camera.yaml
```

It must print `ports free`. If not, run the two `pkill` lines again.

**Terminal 2 (robot): LiDAR and odometry**

```bash
ssh ubuntu@192.168.1.105
source /opt/ros/jazzy/setup.bash && source ~/turtlebot3_ws/install/setup.bash
export ROS_DOMAIN_ID=105 ROS_AUTOMATIC_DISCOVERY_RANGE=SUBNET TURTLEBOT3_MODEL=burger
ros2 launch turtlebot3_bringup robot.launch.py
```

**Terminal 3 (robot): camera**

```bash
ssh ubuntu@192.168.1.105
source /opt/ros/jazzy/setup.bash
export ROS_DOMAIN_ID=105 ROS_AUTOMATIC_DISCOVERY_RANGE=SUBNET
pkill -f usb_cam_node_exe; sleep 1
ros2 run usb_cam usb_cam_node_exe --ros-args -r __ns:=/camera -r __node:=usb_cam \
  --params-file "$HOME/gait-camera.yaml" -p video_device:=/dev/video0
```

The calibration-file errors and "unknown control" lines are harmless. If no
image arrives, list the cameras with `v4l2-ctl --list-devices` and set
`video_device` to the right `/dev/videoN`.

**Terminal 4 (VM): relay, carries the robot's sensors to the VM**

```bash
cd ~/Desktop/protofablab/2026/projects/Group_105
source /opt/ros/jazzy/setup.bash
export ROS_DOMAIN_ID=105 ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST
ssh -T ubuntu@192.168.1.105 'source /opt/ros/jazzy/setup.bash && ROS_DOMAIN_ID=105 /usr/bin/python3 - send' \
  < scripts/relay_ros_sensors.py | python3 scripts/relay_ros_sensors.py receive
```

Enter the robot's password. Wait for all three lines:
`Receiving /scan`, `Receiving /odom`, `Receiving /camera/image_raw/compressed`.

**Terminal 5 (VM): analysis**

```bash
cd ~/Desktop/protofablab/2026/projects/Group_105
source /opt/ros/jazzy/setup.bash && source .venv-ros/bin/activate && source ros2_ws/install/setup.bash
export ROS_DOMAIN_ID=105 ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST
ros2 daemon stop
ros2 launch walk_session session.launch.py \
  with_camera:=true start_camera:=false camera_preview:=true dashboard_start:=true \
  model_dir:="$PWD/walk_analysis_with_camera/models" broker_host:=localhost speak_on_laptop:=false
```

Look for these lines:

- `Live pose preview at http://127.0.0.1:8766/live.mjpg`
- `Camera /camera/image_raw/compressed, model yolov8n, algorithm ankle_spread_v2`
- `Connected to the MQTT broker at localhost:1883`
- `Empty room learned` (keep the walking path empty for the first seconds)

**Terminal 6 (VM): checks**

```bash
cd ~/Desktop/protofablab/2026/projects/Group_105
source /opt/ros/jazzy/setup.bash && source ros2_ws/install/setup.bash
export ROS_DOMAIN_ID=105 ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST
ros2 topic hz /camera/image_raw/compressed    # about 15; Ctrl+C
ros2 topic hz /gait/state                     # 10 or more is needed for step counting; Ctrl+C
ros2 topic echo /gait/health --once           # "ok" when your legs are in the picture
```

### 4.4 Open the dashboard

In **Firefox inside the VM** (not on the Mac): <http://localhost:3000>.
The **Live camera skeleton** panel shows the camera with the skeleton. The
stream alone is at <http://127.0.0.1:8766/live.mjpg>.

---

## Part 5: Measure

1. **Camera placement:** the camera looks at the walking line **from the side**;
   the walker crosses the picture from left to right, hips to feet in view.
   Walking towards or away from the camera counts no steps.
2. In Grafana, click **Start measurement**. A green "API call was successful"
   appears, and terminal 5 prints `Session … started, waiting for the walker`.
3. Walk across the zone and back. **Live steps and cadence** updates every 5 s.
   Each finished walk appears in the walk table, with LiDAR and camera steps.
4. The live preview's label counts every camera step since the start.

A walk is noticed when the walker moves faster than 0.3 m/s for 1 s. A very
slow test of three or four steps may not become a walk in the table; the preview
still counts its steps.

---

## Part 6: Stop

Press Ctrl+C in terminals 5, 4, 3 and 2, then switch the Wi-Fi back. The
dashboard keeps its data; stop it with
`sudo docker compose -f dashboard/docker-compose.yml down`.

---

## Troubleshooting

| What you see | Cause | Fix |
| --- | --- | --- |
| Grafana skeleton panel black, "Waiting for camera frames" | No images reach the analysis | Terminal 6: `ros2 topic hz /camera/image_raw/compressed`. Nothing: restart the relay (terminal 4). |
| Images arrive, but `/gait/health` "does not appear to be published" | The analysis (terminal 5) is not running or crashed | Start terminal 5 again; read its last lines. |
| Terminal 5: `Stale camera timestamp` | Robot and VM clocks differed when the relay started | Ctrl+C in terminal 4 and start the relay again. |
| Terminal 5: `Could not start the camera preview: Address already in use` | An old analysis still runs | Ctrl+C in terminal 5, run the clean-up of terminal 1, start terminal 5 again. |
| Terminal 5 says `algorithm ankle_lift_v1` | An old version still runs | As above. |
| "Start measurement" shows "An error has occurred" | The analysis is not running with `dashboard_start:=true`, or Grafana is open on the Mac | Run terminal 5 as written; open Grafana in the VM's Firefox. |
| "Live steps and cadence" stays empty | Telegraf has an old configuration | `sudo docker compose -f dashboard/docker-compose.yml up -d --pull never --force-recreate telegraf grafana` |
| `ros2 topic hz /gait/state` below 10 | The VM is too slow for step counting | Close other programs; give the VM more CPU cores. |
| Camera steps too few or too many | Camera placement, or thresholds | Side view, whole legs visible. Thresholds: `ros2_ws/src/gait_monitor/config/params.yaml`. |
| Robot camera: no image | Wrong device | On the robot: `v4l2-ctl --list-devices`, then set `video_device`. |
| `ssh` cannot reach the robot | Wrong Wi-Fi or address | Mac on the robot's Wi-Fi; `ping 192.168.1.105`. |

More details: [ros2_ws/README.md](ros2_ws/README.md) (measurement details) and
[dashboard/README.md](dashboard/README.md) (dashboard).
