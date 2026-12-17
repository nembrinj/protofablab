# Robot-Guided Home Rehabilitation

Monitoring and therapist feedback between physiotherapy sessions, using a TurtleBot3 Burger.

Group 105 project for the Prototyping and Fabrication course. **[Project report](report.md)** · [Video of the final demo](https://youtu.be/BsxJ3i3dZbc)

## Team

- Leonid Pomortsev: LiDAR, camera step count, navigation, session logic, and dashboard
- Matin Mahmoudzadeh: camera mount, the camera on the robot, and the first step counter from video

## Presentations

| Presentation | Slides                                               |
| ------------ | ---------------------------------------------------- |
| Initial      | [presentation_initial.pdf](presentation_initial.pdf) |
| Mid-term     | [presentation_midterm.pdf](presentation_midterm.pdf) |
| Final        | [presentation_final.pdf](presentation_final.pdf)     |

## Problem

Gait rehabilitation depends on walking exercises that patients do at home, alone. Patients lose the rhythm, get tired, and stop early. The physiotherapist sees none of it, only what the patient remembers at the next appointment.

## Solution

A robot that films and watches the walking exercise at home, between appointments. It:

- **follows**: drives beside the patient, a little ahead, and keeps their legs in the camera picture;
- **measures**: steps per minute, walking speed and stops, with its LiDAR and the camera;
- **gives feedback**: speaks to the patient when they stop;
- **reports**: sends the numbers of each walk to the physiotherapist's dashboard.

## Proof of concept

The proof of concept shows that a small robot can accompany a walking exercise by itself: drive beside the walker, count their steps, speak when they stop, and give the physiotherapist the numbers of each walk.

One healthy volunteer walks back and forth on a straight, flat path. The robot works in two ways:

- **Driving**: it drives beside the person, a little ahead, with the camera on their legs. This is the final demo.
- **Parked**: it stands beside the walking path and measures the part of each walk in front of it.

In both, it measures each walk, speaks to the person, and sends the numbers to the dashboard.

Later, outside the proof of concept: heart rate from a chest strap, noticing a scream or a fall, and a beat to walk to.

### Evaluation

- **Step accuracy**: steps per minute compared with a step count by hand, from a video of the walk, for the LiDAR and the camera. First goal: within ±5%.
- **Framing**: how much of the walking time the camera sees both legs.
- **Reaction time**: how quickly the robot notices that the person has stopped, and speaks.

What we measured, what worked and what did not: [results](report.md#discussion-of-achieved-results) in the report.

### Limitations

- Not a clinical device, and not tested with patients.
- Provides no physical support.
- Complements physiotherapy sessions and does not replace them.
- Tested on a flat lab floor only.
- Run by one person alone, as at home: the robot stops by itself when the walker stops or walks away, but not for someone who steps into it from the side ([ADR 8](docs/decisions/0008-one-person-runs-it-alone.md)).

## Architecture

![System architecture](docs/img/architecture.svg)

A webcam on the robot streams video to a laptop. The robot's LiDAR finds where the walker is and how fast they walk. The robot records the session, video included, and the laptop gets the recording at the end. The laptop counts the steps in the video, runs the session logic, and speaks to the walker. While the robot drives beside the walker, the tracker and the follower run on the robot, so the following does not wait for the Wi-Fi. The numbers of each walk go to a Grafana dashboard over MQTT. See [docs/architecture.md](docs/architecture.md) for the components and interfaces, and [docs/decisions/](docs/decisions/) for the design decisions.

## Build and test

The ROS 2 packages are in [`ros2_ws/`](ros2_ws/) and need ROS 2 Jazzy on Ubuntu 24.04. Which build depends on what runs on the computer:

| What runs | Build |
| --- | --- |
| LiDAR, session, dashboard, driving beside the walker, driving to the spot, simulation | Without the camera, below |
| The camera as well (`with_camera:=true`) | With the camera, below: the pose model needs Python packages that ROS does not bring, so they get an environment of their own |

Built without the camera, `gait_monitor` starts but processes no images: `No module named 'ultralytics'`.

The [workspace README](ros2_ws/README.md) covers camera and LiDAR processing in one environment, the camera on the robot, watching it in RViz, and recording and replaying it.

### Without the camera

```bash
source /opt/ros/jazzy/setup.bash
cd ros2_ws
rosdep install --from-paths src --ignore-src -y   # once, after rosdep update: libraries the packages need
colcon build --symlink-install
source install/setup.bash
```

`rosdep install` also installs Nav2, Cartographer and Gazebo, for `drive_to_spot` and `walk_simulation`; a computer that runs neither does not need them, and the build does not either.

### With the camera

```bash
bash scripts/setup_ros.sh
source /opt/ros/jazzy/setup.bash
source .venv-ros/bin/activate
source ros2_ws/install/setup.bash
```

Needs `python3-venv` (`python3.12-venv` on Ubuntu 24.04), and `rosdep` set up (`sudo rosdep init` once, then `rosdep update`). The script builds the workspace with the environment's Python, so the nodes find the pose model's packages; a later plain `colcon build` loses that. Then download the model: `python -m walk_analysis download-model --model yolo11n` (`--model lite` too, to try MediaPipe: `camera_model:=lite`). If `import mediapipe` fails with a `numpy` error, a newer `numpy` in `~/.local` is in the way: `export PYTHONNOUSERSITE=1`.

### Tests

```bash
cd ros2_ws
colcon test; colcon test-result --verbose   # tests and lint
```

`colcon test` reports `walk_analysis` as failed, because it finds no tests in it; `check_logic.py` runs them (the step counting).

Without ROS, run `python scripts/check_logic.py` and `python scripts/demo_combined.py` from this folder. The demo passes synthetic camera and LiDAR measurements through the actual session and MQTT serialization code.

A demo with the robot is one command on the laptop, `ros2_ws/robot/demo.sh left` (or `right`, the side of the path), on ProFab or a phone's hotspot: [robot README](ros2_ws/robot/README.md) ([ADR 10](docs/decisions/0010-one-command-starts-the-demo.md)). `demo.sh --replay <recording>` plays a demo again on the laptop alone. How to run each package, and the test steps for the real robot, are in the package READMEs: [`lidar_person_tracker`](ros2_ws/src/lidar_person_tracker/README.md), [`gait_monitor`](ros2_ws/src/gait_monitor/README.md) (steps from the camera), [`walk_session`](ros2_ws/src/walk_session/README.md) (also starts a whole session, and RViz to watch it), [`session_reporter`](ros2_ws/src/session_reporter/README.md), [`walker_follower`](ros2_ws/src/walker_follower/README.md) and [`drive_guard`](ros2_ws/src/drive_guard/README.md), which runs on the robot. To try the driving without a robot, [`walk_simulation`](ros2_ws/src/walk_simulation/README.md) simulates it in Gazebo, with a walking person. [`drive_to_spot`](ros2_ws/src/drive_to_spot/README.md) maps a room and drives the robot to its spot. The dashboard runs in Docker: see [`dashboard/`](dashboard/README.md). The offline video prototype has its own [README](walk_analysis_with_camera/README.md).

## Hardware

- TurtleBot3 Burger
- Additional equipment: see [required-equipment.md](required-equipment.md)

## Demo

[![Video of the final demo](docs/img/demo-video.jpg)](https://youtu.be/BsxJ3i3dZbc)

First the simulation, then the real robot with the live view, the robot's camera and the dashboard. [Watch it on YouTube](https://youtu.be/BsxJ3i3dZbc).

## Repository structure

```text
.
├── README.md                    # This page
├── report.md                    # Project report
├── journal.csv                  # Who did what, and when
├── required-equipment.md        # Hardware we use or borrow from the lab
├── presentation_initial.pdf     # Initial idea presentation
├── presentation_midterm.pdf     # Mid-term presentation
├── presentation_final.pdf       # Final presentation
├── docs/
│   ├── architecture.md          # System architecture and interfaces
│   ├── decisions/               # Design decision records
│   └── img/                     # Diagrams and pictures
├── dashboard/                   # Physiotherapist dashboard (Docker Compose)
├── ros2_ws/robot/               # One command for a demo; what starts on the robot
├── ros2_ws/src/
│   ├── gait_interfaces/         # Messages shared by our nodes
│   ├── lidar_person_tracker/    # Finds the walker in the LiDAR scan
│   ├── gait_monitor/            # Steps from the camera
│   ├── walk_session/            # Walks, stops and spoken cues
│   ├── session_reporter/        # Sends the results to the dashboard
│   ├── walker_follower/         # Drives the robot beside the walker
│   ├── drive_guard/             # On the robot: stops it when the commands stop
│   ├── drive_to_spot/           # Maps a room and drives to a spot in it, with Nav2
│   ├── walk_simulation/         # Gazebo: the robot and a walking person
│   └── walk_analysis            # Link to walk_analysis_with_camera/
├── scripts/                     # Setup with the camera, checks without ROS
├── 3d_camera_stand/             # 3D-printed camera mount
└── walk_analysis_with_camera/   # Gait and cadence analysis from video
```
