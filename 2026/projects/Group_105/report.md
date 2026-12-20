# Robot-Guided Home Rehabilitation: project report

A small robot that drives beside a person during a walking exercise, counts their steps, speaks to them when they stop, and sends each walk to their physiotherapist.

Group 105, Prototyping and Fabrication: Leonid Pomortsev and Matin Mahmoudzadeh

![The robot drives beside the walker](docs/img/robot-and-walker.jpg)

## Table of contents

- [Concept](#concept)
- [Proof of concept](#proof-of-concept)
  - [Introduction](#introduction)
  - [Overview of functionalities](#overview-of-functionalities)
  - [System overview](#system-overview)
  - [Mechanical implementation](#mechanical-implementation)
  - [Software implementation](#software-implementation)
  - [Discussion of achieved results](#discussion-of-achieved-results)
- [Proof-of-concept guidelines](#proof-of-concept-guidelines)
  - [Installation](#installation)
  - [Run instructions](#run-instructions)
  - [Code structure](#code-structure)
- [Project material](#project-material)
- [AI attribution](#ai-attribution)

## Concept

After surgery or a stroke, people practise walking at home, alone, between their appointments with the physiotherapist. Some get tired and stop early, and nobody notices. At the next appointment, the physiotherapist has only what the patient remembers.

Our idea is a robot that accompanies this exercise by itself:

| It | By |
| --- | --- |
| **Follows** | Driving beside the walker, a little ahead, with a camera on their legs |
| **Measures** | Counting steps, walking speed and stops, with a LiDAR and the camera |
| **Speaks** | Telling the walker to take their time when they stop |
| **Reports** | Sending the numbers of each walk to the physiotherapist's dashboard |

The robot supports the physiotherapist and does not replace them. It gives no physical support and is not a medical device.

The concept changed twice, each time because of a limit we met:

| Idea | The robot | Why it changed |
| --- | --- | --- |
| Coach | Leads the walk and sets a beat to walk to | A TurtleBot3 drives at about 0.2 m/s, slower than people walk |
| Watcher | Stands beside the path and counts | From one spot, the camera sees only 3–4 m of the walk |
| **Companion** | Drives beside the walker, forward on the way there and backward on the way back | What we built |

## Proof of concept

### Introduction

The proof of concept shows that a small robot can accompany a walking exercise by itself, from the first step to the dashboard. One healthy person walks slowly back and forth on a straight, flat path. The robot, a TurtleBot3 Burger with a webcam, drives beside them.

[![Watch the video of the final demo](docs/img/demo-video.jpg)](https://youtu.be/BsxJ3i3dZbc)

**[Watch the video](https://youtu.be/BsxJ3i3dZbc)** on YouTube. First the simulation, then the real robot: the LiDAR's view with the walker's legs in green, the walk filmed from outside, the robot's camera with the legs the pose model found, and the dashboard with the result. The screen of the real run is a replay of its recording.

### Overview of functionalities

| Step | What happens |
| --- | --- |
| 1. Start | One command on the laptop starts everything. The robot, placed beside the path, remembers the empty room |
| 2. Get ready | The walker stands beside the robot for 2 seconds. The screen shows where, with a box that turns from yellow to green |
| 3. Walk | The robot drives along, 0.3 m ahead of the walker, at their speed |
| 4. Stop | The robot stops too. After 3 seconds, the laptop says: "Take your time, start again when ready" |
| 5. Turn | The walk ends, and its numbers appear on the dashboard within seconds. The robot drives backward for the walk back |
| 6. End | Ctrl+C stops the robot, sends the last walk, and copies the recording to the laptop |

The robot also stops when it loses the walker, when the laptop or the Wi-Fi is gone, and before something in its way. It is made so that the walker can run all of this alone, as at home.

![The dashboard with the two walks of the final demo](docs/img/dashboard.png)

*The dashboard after the final demo: two walks, with the step rates of the LiDAR and the camera side by side.*

### System overview

![System architecture: what runs where, and how it communicates](docs/img/architecture.svg)

| Where | What runs there | Technology |
| --- | --- | --- |
| Robot (Raspberry Pi) | Drivers for wheels, LiDAR and camera; finding the walker; driving; the safety guard; the recording | ROS 2 Jazzy, Python |
| Laptop | Counting steps in the video; the session: walks, stops, spoken cues; the live view | ROS 2 Jazzy, Python, YOLO11n Pose, RViz |
| Laptop, in Docker | The dashboard | Mosquitto, Telegraf, InfluxDB, Grafana |

| Between | Technology | Content |
| --- | --- | --- |
| Programs on the robot | ROS 2 topics | Scans, odometry, the walker's position, speed commands |
| Robot → laptop | ROS 2 topics over Wi-Fi | The walker's position, speed and steps; the camera's frames, 10 per second as JPEG |
| Laptop → robot | ROS 2 topic over Wi-Fi | "The session is running", 5 times per second. Without it, the robot stops |
| Laptop → dashboard | MQTT | One JSON message per walk |

Everything that moves the wheels runs on the robot, so driving does not wait for the Wi-Fi. The heavy image processing runs on the laptop. All components, topics and messages are described in the [architecture](docs/architecture.md), and the reasons for our choices in the [design decisions](docs/decisions/).

### Mechanical implementation

We used the TurtleBot3 Burger as it is and added a Logitech Brio 105 webcam on a mount that we designed and 3D-printed ([files](3d_camera_stand/)).

![The camera mount: model and side view](3d_camera_stand/Brio105_Side_V4_Assembly.png)

| Requirement | Solution |
| --- | --- |
| The camera points to the side, at the walker's legs | The mount hangs on the robot's side |
| It must not block the LiDAR, which scans just above the top deck | It is fixed to the second deck, and the camera sits below the scan |
| It holds without changes to the robot | An anchor plate (blue) uses the existing slots of the deck |
| The webcam's own clip must fit | The holder (orange) ends in a rail 6 mm thick, with 76 mm of free space for the clip |

It is printed in two parts: the anchor plate and the holder. The full list of hardware is in [required-equipment.md](required-equipment.md).

### Software implementation

**Finding the walker and counting steps with the LiDAR** ([`lidar_person_tracker`](ros2_ws/src/lidar_person_tracker/README.md)). The LiDAR sees a slice of the room at shin height, about 9 times per second.

![How the LiDAR finds the walker, follows them and counts their steps](docs/img/lidar-steps.svg)

- *Find:* the robot compares each scan with the empty room. What is new on the path is the walker.
- *Follow:* once the robot drives, the whole room moves in its scans. It then keeps to the points near the walker's last position and uses its wheel odometry to take out its own movement.
- *Count:* the legs open and close with each step. One step counts when they close by 12 cm and the walker has moved on by 15 cm, so shifting weight on the spot does not count.

**Counting steps with the camera** ([`gait_monitor`](ros2_ws/src/gait_monitor/README.md)). The pose model YOLO11n finds the ankles in each frame, and the program measures how the picture moves around them, compared with the floor. One step counts when a foot has swung and stands again. In the final demo an older rule still counted: one step when the ankles opened wide and closed again. The camera counts only while the legs are in its picture. The LiDAR sees the whole walk, so its count is the main one and the camera's is a second opinion.

**Driving beside the walker** ([`walker_follower`](ros2_ws/src/walker_follower/README.md)). The robot drives at the walker's speed, plus a correction that keeps it 0.3 m ahead. It turns only to hold its direction along the path.

**Stopping safely** ([`drive_guard`](ros2_ws/src/drive_guard/README.md)). The TurtleBot3 keeps driving at the last speed it was told, even when the connection is gone. So every speed command passes through a small program on the robot. It stops the robot when commands or scans stop for 0.5 s, or when something is nearer than 0.35 m in its way.

**The session** ([`walk_session`](ros2_ws/src/walk_session/README.md), [`session_reporter`](ros2_ws/src/session_reporter/README.md)). It decides when a walk starts and ends and when the walker has stopped, has the cue spoken, and sends the numbers of each walk to the [dashboard](dashboard/README.md). If the dashboard cannot be reached, the walks wait and are sent later.

**How we worked.** Each feature went through three stages: tests with made-up data, then a [simulation](ros2_ws/src/walk_simulation/README.md) with a walking person and replays of lab recordings, and only then the real robot. The logic is kept apart from ROS, so more than 400 automatic tests run in seconds on any computer.

### Discussion of achieved results

**The final demo.** One walk forward and one back, 75 seconds, with the robot at about 0.2 m/s:

| | Walk 1 | Walk 2 |
| --- | --- | --- |
| Duration | 27.7 s | 17.3 s |
| Steps, LiDAR | 13: 4 into the start box, 9 beside the robot | 8 |
| Steps, counted by hand | 9 beside the robot | 8, or 7: a wheel broke at the last one |
| Steps, camera (older rule) | 9 | 4 |
| Part of the walking time in which the camera saw the legs | 78 % | 58 % |
| Steps per minute, LiDAR / camera | 46 / 40 | 44 / 38 |
| Speed | 0.27 m/s | 0.26 m/s |
| Stops | 1 | 0 |

Beside the robot, the LiDAR's count matches the count by hand in both walks. Walk 1 began too early, when the walker walked into the start box; the 4 steps there were not counted by hand. The camera counts fewer steps because it saw only a part of each walk, and its step rate is 6 per minute lower.

**The camera's new rule.** After the demo we compared both rules with a count by hand, on the frames that the laptop had processed live ([ADR 12](docs/decisions/0012-the-camera-counts-steps-by-foot-motion.md)):

| Steps | By hand | LiDAR | Camera, older rule | Camera, new rule |
| --- | --- | --- | --- | --- |
| Earlier recording, four walks | 27, without the turns | 31 (with the turns) | 68 | 27 |
| Final demo, walk there beside the robot | 9 | 9 | 9 | 8 |
| Final demo, walk back | 8 | 8 | 4 | 8 |

Both rules are shown without the filter we used in the demo, which kept only the camera's steps at moments when the LiDAR saw the walker move. It hid false steps, but also dropped real ones, so we removed it.

The older rule also counted while the walker stood, because the pose model's ankle points jump from one foot to the other. The new rule hardly does, so we switched to it. It is not better everywhere: it misses steps when the laptop skips frames, and in replays of the demo through the whole system it counted 6 of the 9 steps on the walk there, and 9 or 10 instead of 8 on the walk back, the turn included.

We stopped the demo before walk 2 had ended, and the session did not send unfinished walks at that time. We changed this the same evening; the numbers of walk 2 come from replaying the recording with the new version.

**What worked, and what did not:**

| | Worked | Limitations |
| --- | --- | --- |
| **Follows** | Drove beside the walker in both directions, and stopped about 0.3 m ahead when they stood still | It is too slow for a normal walk: people walk at 0.6–0.95 m/s, the robot drives at 0.2 m/s. Even in the final demo the walker was a little faster, so the robot drove level with them, not ahead. It does not adjust its distance to the side by design, only the direction. |
| **Measures** | LiDAR steps beside the robot correct in both walks shown in the final demo | The camera's older rule counted more than twice the real steps on an earlier recording, so we replaced it. |
| **Speaks** | The cue came 3–4 s after the walker stood still | Intentionally, only one sentence, from the laptop and not from the robot. The voice is hard to understand. On one lab day the laptop's sound was off, and the walker heard nothing. In the final demo, the wait in the start box counted as a stop, so the cue came before the walk had really begun |
| **Reports** | Each walk on the dashboard, seconds after it ended | The trend over many sessions is built, but was not used. |
| **Gets to its place** | In the simulation, the robot drives to its place by itself, with a map (Nav2) | Not used on the real robot: we placed it by hand. |

**What the real robot taught us.** Each of these problems appeared only in the lab:

| What we saw | What we changed | Result |
| --- | --- | --- |
| A stop command was lost over the Wi-Fi, and the robot drove on for about 7 m | The guard on the robot | Stops 0.5 s after the last command |
| The robot turned by 40° during a drive | The robot holds its direction | Within 3.3° over 6.5 m |
| The Wi-Fi paused for up to 1.4 s, and the robot stopped again and again | Finding the walker and driving moved from the laptop to the robot | Driving no longer waits for the Wi-Fi |
| The camera sees only legs, and MediaPipe found a person in at most 42 % of the frames | YOLO, which also finds parts of a body | 78 % on the same recording |
| Walkers did not know where to stand | A box on the screen, yellow and then green | The walker sees where to stand and when the robot is ready |

**Limits.** We tested with healthy people, not with patients, and only on flat indoor floors. The robot looks ahead and behind, but does not stop for someone who steps into it from the side. The other limits are listed under [Safety](docs/architecture.md#safety).

**Next steps.** First, compare many more walks with a count by hand. Then a faster robot, a speaker on the robot itself, and driving to its place by itself in a real room.

**Who did what:**

| Leonid Pomortsev | Matin Mahmoudzadeh |
| --- | --- |
| Finding the walker and counting steps with the LiDAR, the camera's ROS 2 node since December, with YOLO as its pose model, driving, the safety guard, the session, the dashboard, the simulation, the demo. | The camera mount, the camera on the robot, the first step counter from video with its pose models, the first version of the camera's ROS 2 node, both algorithms by which the camera counts steps. |

The [journal](journal.csv) lists who did what and when.

## Proof-of-concept guidelines

### Installation

You need a laptop with Ubuntu 24.04, [ROS 2 Jazzy](https://docs.ros.org/en/jazzy/Installation.html) and Docker, and a TurtleBot3 Burger with ROS 2 Jazzy. In this folder, on the laptop:

```bash
bash scripts/setup_ros.sh                                  # installs the libraries, builds all packages
source /opt/ros/jazzy/setup.bash
source .venv-ros/bin/activate
source ros2_ws/install/setup.bash
python -m walk_analysis download-model --model yolo11n     # the pose model
docker compose -f dashboard/docker-compose.yml up -d       # the dashboard, http://localhost:3000
```

The robot is set up once, from the laptop: an ssh key, our code, and the services that start with the robot. The four steps are in the [robot README](ros2_ws/robot/README.md#once). More on building, also without the camera: [workspace README](ros2_ws/README.md#install).

### Run instructions

**With the robot.** Place it beside a clear, straight path, 1–2 m away and parallel to it. Switch it on and wait a minute. Then, on the laptop:

```bash
ros2_ws/robot/demo.sh left      # or right: the side of the robot the path is on
```

1. Keep the path clear until the laptop's log says `Empty room learned`.
2. Stand in the yellow box shown on the screen until it turns green.
3. Walk slowly, about 1 m in 6 seconds. Stop, turn and walk back as you like.
4. Press Ctrl+C to end. To stop the robot at any time: stand still, press Ctrl+C, or lift it.

**Without the robot:**

| To see | Run |
| --- | --- |
| A recorded demo again | `ros2_ws/robot/demo.sh --replay <recording>` |
| The robot and a walking person in the simulation | The two commands in the [simulation README](ros2_ws/src/walk_simulation/README.md#run) |
| The tests, without ROS | `python scripts/check_logic.py` |

Recordings are not part of this repository.

### Code structure

```text
├── ros2_ws/
│   ├── robot/                   # demo.sh: one command for the demo; the robot's services
│   └── src/
│       ├── lidar_person_tracker/    # LiDAR → where the walker is, and their steps
│       ├── walker_follower/         # drives beside the walker
│       ├── drive_guard/             # stops the robot by itself
│       ├── gait_monitor/            # camera → steps
│       ├── walk_session/            # walks, stops, spoken cues, live view
│       ├── session_reporter/        # walks → MQTT
│       ├── drive_to_spot/           # map and navigation (Nav2)
│       ├── walk_simulation/         # Gazebo world with a walking person
│       └── gait_interfaces/         # messages between our programs
├── walk_analysis_with_camera/   # pose models and step count from video, with notebooks
├── dashboard/                   # Mosquitto, Telegraf, InfluxDB, Grafana
├── 3d_camera_stand/             # the 3D-printed camera mount
├── scripts/                     # installation, and checks without ROS
└── docs/                        # architecture, design decisions, images
```

The README of each package says what it does, how to run and test it, and where it fails. `gait_interfaces` only holds message definitions.

## Project material

| | |
| --- | --- |
| Presentations | [Initial idea](presentation_initial.pdf), [mid-term](presentation_midterm.pdf), [final](presentation_final.pdf) |
| Video | [Final demo, on YouTube](https://youtu.be/BsxJ3i3dZbc) |
| Documentation | [Architecture](docs/architecture.md), [design decisions](docs/decisions/), [equipment](required-equipment.md), [journal](journal.csv) |

## AI attribution

Made with the [AI Attribution Toolkit](https://aiattribution.github.io/).

**Project**

- Abbreviated: [AIA Ph SeCe Hin R Claude Opus, ChatGPT v1.0](https://aiattribution.github.io/statements/AIA-Ph-SeCe-Hin-R-?model=Claude%20Opus%2C%20ChatGPT-v1.0)
- Expanded: This work was primarily human-created. AI was used to make stylistic edits, such as changes to structure, wording, and clarity. AI was used to make content edits, such as changes to scope, information, and ideas. AI was prompted for its contributions, or AI assistance was enabled. AI-generated content was reviewed and approved. The following model(s) or application(s) were used: Claude Opus, ChatGPT.

**Report**

- Abbreviated: [AIA Ph SeNc Hin R Claude Opus v1.0](https://aiattribution.github.io/statements/AIA-Ph-SeNc-Hin-R-?model=Claude%20Opus-v1.0)
- Expanded: This work was primarily human-created. AI was used to make stylistic edits, such as changes to structure, wording, and clarity. AI was used to make new content, such as text, images, analysis, and ideas. AI was prompted for its contributions, or AI assistance was enabled. AI-generated content was reviewed and approved. The following model(s) or application(s) were used: Claude Opus.
