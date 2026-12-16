# Adaptive Training Assistant

*Group 102 · ProtoFab 2026*

A TurtleBot3 that coaches arm-raise exercises. It finds the user, stands in
front of them, counts the repetitions, follows the heart rate and speaks
short feedback. A Node-RED dashboard shows the camera, the numbers and the
training history, and lets the trainer set the limits.

<p align="center"><img src="docs/images/robot.jpg" alt="The robot: TurtleBot3 with the LiDAR, a tilting USB camera on the SG90 servo and the JBL speaker in the printed holder" width="400"></p>
<p align="center"><sub>AI-enhanced photo of the robot prototype</sub></p>

## Table of contents

1. [Concept](#1-concept)
2. [Proof-of-concept](#2-proof-of-concept)
   1. [Introduction](#21-introduction)
   2. [Overview of functionalities](#22-overview-of-functionalities)
   3. [System overview](#23-system-overview)
   4. [Mechanical implementation](#24-mechanical-implementation)
   5. [Software implementation](#25-software-implementation)
   6. [Discussion of achieved results](#26-discussion-of-achieved-results)
3. [Proof-of-concept guidelines](#3-proof-of-concept-guidelines)
   1. [Installation](#31-installation)
   2. [Run instructions](#32-run-instructions)
   3. [Code structure](#33-code-structure)
4. [Video and images](#4-video-and-images)
5. [AI attribution](#5-ai-attribution)

---

## 1. Concept

Training at home without a coach has two problems: nobody checks that the
exercise is done fully, and nobody notices when the body reacts badly. Our
idea is an **interactive training companion**: a small mobile robot that
combines computer vision, wearable sensors, robotics and training logic.
Two words drive the design:

- **Adaptive**: it reacts in the moment to the user's movement and heart
  rate. It counts each repetition, speaks right away, warns, ends a set with
  a break and calls for help in an emergency.
- **Personalized**: the session fits the person. A trainer (physiotherapist,
  coach) sets the sets, repetitions, heart-rate limits, break, voice and how
  much the robot talks; the history suggests the next session.

In the long term it would offer several exercises with plans based on the
user's abilities and goals, voice commands through a microphone, more body
measurements (e.g. blood oxygen) compared with the user's own reference,
and a history per exercise.

## 2. Proof-of-concept

### 2.1 Introduction

The goal of the proof-of-concept is to show that the robot **reacts to the
heart rate** and gives **immediate feedback**. It runs one exercise, **arm
raises** (both arms above the shoulders, then down), in sets. It uses a TurtleBot3 Burger with a USB
front camera, a camera-tilt servo, a Polar H10 chest strap and a
Bluetooth speaker. All the processing runs in ROS 2 Jazzy on a laptop; the
robot streams its camera, LiDAR and odometry, drives its wheels and speaks.

### 2.2 Overview of functionalities

| Functionality | How |
|---|---|
| Find the user | The robot turns step by step while the servo sweeps the camera up and down, until MediaPipe finds a person |
| Position itself | Turns until the shoulders are centred in the image, then drives to **1.3 m**, measured by the LiDAR (the user's legs) |
| Keep the body in view | The servo tilts the camera so the shoulders stay in the middle of the image |
| Start / stop | 👍 held for 2 s starts a set, 👎 held for 2 s ends it (MediaPipe Gesture Recognizer) |
| Count | A repetition = both wrists go above the shoulders and come back down; duration, pace and count are published after each one |
| Heart rate | Polar H10 over Bluetooth Low Energy (or a simulator for testing) |
| Heart-rate checks | A set starts only below *Start below* bpm (rested enough). At 50 % of the set: a too small rise → the set ends with a break, then the next set; a too fast rise → warning. Above the maximum → warning. Below 40 bpm for 10 s → emergency: the session stops, the robot says it is calling an ambulance and the dashboard shows a red alert (the call is simulated) |
| Sets and session | **Start** on the dashboard begins a session of *N* sets, always with a new search; **Stop** ends it with a short summary (sets, repetitions, exercise time, peak heart rate) and the robot stands still |
| Spoken feedback | Short, varied sentences spoken on the robot with Piper (neural voice), at 3 feedback levels (safety messages are always spoken). The trainer picks the voice and speed |
| Dashboard | Live page (camera, repetitions, set, heart rate, state, feedback, charts) and History page (trainer settings: exercise, sets, repetitions, break length, heart-rate limits, voice; suggestion for next time; saved sets) |

A session, step by step:

![Session states: WAITING, SEARCHING, CENTERING, READY, IN_PROGRESS, FINISHED](docs/images/session_states.png)

Feedback levels (chosen by the trainer):

| Message | 1 Detailed | 2 Moderate | 3 Minimal |
|---|:---:|:---:|:---:|
| Heart-rate breaks and warnings (safety) | ✔ | ✔ | ✔ |
| Start, end, instructions | ✔ | ✔ | ✔ |
| Halfway | ✔ | ✔ | – |
| After every repetition | ✔ | – | – |

### 2.3 System overview

![System overview: the robot (camera, LiDAR, wheels, ESP32 servo, voice), the ROS 2 nodes on the laptop, the Polar strap and the dashboard](docs/images/system_overview.png)

| Component | Runs on | What it does | Technology | Communicates with |
|---|---|---|---|---|
| Camera driver | Pi | Streams JPEG images | `usb_cam`, ROS 2 | `/image_raw/compressed` over Wi-Fi (DDS) |
| LiDAR | Pi | 360° distance scan | LDS-02, `turtlebot3_bringup` | `/scan` (DDS) |
| TurtleBot3 base | Pi | Drives the wheels, publishes odometry | `turtlebot3_bringup` | `/cmd_vel`, `/odom` (DDS) |
| Perception | Laptop | Pose, tracking point, LiDAR distance, gestures, repetitions | Python, MediaPipe, OpenCV, leg detection | ROS 2 topics |
| Robot control | Laptop | Search, centring, distance, camera tilt | Python, slow constant speeds | ROS 2 topics |
| Servo | ESP32 | Moves the SG90 to the received angle | Arduino, Wi-Fi | UDP port 4210 from `servo_tilt`, angle as text (`"72.50"`) |
| Training logic | Laptop | Session/set states, heart-rate checks, feedback | Python, ROS 2 | ROS 2 topics (JSON in `String` for settings and repetitions) |
| Heart rate | Laptop | Reads the Polar H10 | `bleak` (Bluetooth LE) | BLE *Heart Rate Measurement* → `/heart_rate` |
| Voice | Pi | Speaks every feedback sentence | Piper (neural TTS), PulseAudio, Bluetooth speaker | `/training/feedback`, `/training/voice` |
| Bridge | Laptop | Exposes ROS 2 topics to the web | `rosbridge_server` | WebSocket, JSON |
| Dashboard | Laptop | Live view, controls, settings, history | Node-RED, Dashboard 2.0, `node-red-contrib-ros2-suite` | rosbridge; settings and history saved as JSON files |

All devices are on the same Wi-Fi, with
`ROS_DOMAIN_ID=102`. The full list of topics and messages is in
[docs/software.md](docs/software.md).

### 2.4 Mechanical implementation

The USB camera looks **forward**, like the LiDAR, so the robot faces the
user and keeps its distance by driving forwards and backwards. To
see a standing or seated person from the floor, the camera sits on a
**tilting mount** moved by an SG90 servo.

The camera and servo parts were designed in Fusion 360 and 3D-printed (PLA).
The speaker holder was designed separately in CAD:

| Part | File | Role |
|---|---|---|
| Top plate | [top_plate.stl](models/top_plate.stl) | Plate above the LiDAR for the mount and speaker |
| Support column | [support_column.stl](models/support_column.stl) | Spacers under the top plate |
| Camera holder | [camera_holder.stl](models/camera_holder.stl) | Holds the USB camera |
| Camera pivot support | [camera_pivot_support.stl](models/camera_pivot_support.stl) | Carries the tilt axis |
| Servo mount | [servo_mount.stl](models/servo_mount.stl) | Holds the SG90 next to the pivot |
| Speaker holder | [speaker_holder.stl](models/speaker_holder.stl) | Holds the Bluetooth speaker |

`servo_tilt_node.py` limits the servo to **45°–130°**, so the mount never
hits the robot. A higher angle points the camera higher; at start the servo
goes to 70°. The ESP32 only moves
the servo to the angle it receives over Wi-Fi; it is powered by the Pi's
USB.

![Exploded view in Fusion 360: the printed speaker holder, camera holder, pivot support and servo mount on the TurtleBot3](docs/images/printed_parts.gif)

### 2.5 Software implementation

Everything is one ROS 2 Python package (`adaptive_training_assistance`),
a message package (`adaptive_training_assistant_msgs`) and a LiDAR
leg-detection package (`lidar_person_detection`). Tuning values are constants 
at the top of each node's file.

- **`person_detection`**: MediaPipe Pose; publishes the smoothed shoulder
  midpoint, all 33 landmarks and an annotated preview image.
- **`lidar_distance`**: passes the scan to the leg detection of
  `lidar_person_detection` (clusters → legs → pairs of legs = people) and
  keeps the pair in the camera's direction, so furniture is ignored.
- **`robot_base`**: turns to centre the shoulders and drives to 1.3 m in small
  steps, pausing so the servo can re-centre the shoulders; without
  a person it alternates servo sweeps and 0.5 rad turns. It stands still
  during the exercise and stops on Ctrl+C or lost odometry.
- **`servo_tilt`**: keeps the shoulders vertically centred, does the search
  sweep and sends each angle to the ESP32 over UDP.
- **`gesture`**: MediaPipe Gesture Recognizer, only when ready or
  exercising; held 2 s, ignored while the arms are raised.
- **`exercise_counter`**: wrists above the shoulders and back down = one
  repetition, published as JSON (count, duration, pace).
- **`training_logic`**: the session state machine (diagram above), the
  heart-rate checks, breaks and the choice of sentences by importance and
  feedback level.
- **`heart_rate`** / **`heart_rate_sim`**: Polar strap over `bleak`, or a
  fixed simulated value (`HEART_RATE` in the code).
- **`voice_feedback`** (Pi): one Piper process kept running, so sentences
  start without delay; switches to the voice picked by the trainer.
- **Node-RED** (through rosbridge): shows the topics, sends Start/Stop and
  the settings, and saves settings and finished sets to JSON files.

Details per node, all topics and message types: [docs/software.md](docs/software.md).

![Live page: camera, numbers, feedback level, trends](docs/images/dashboard_live.png)
![History: settings and saved sets](docs/images/dashboard_history.png)

### 2.6 Discussion of achieved results

**What works.** The full workflow runs on the real robot: the robot finds a
person, centres them, reaches the distance, waits for 👍, counts the
repetitions, follows the heart rate, speaks and shows everything on the
dashboard. The demo videos show the distance control, the detailed
feedback level and the three heart-rate cases (normal, no rise, fast rise).

**Problems we met and how we solved them.**

- *Distance.* A distance from the camera image depends on the person's size
  and is noisy, so the LiDAR measures it: leg detection, matched with the
  camera's direction.
- *State jumping between READY and CENTERING.* Noisy landmarks and Wi-Fi
  delays (camera gaps of up to 0.6 s over the phone hotspot) made the robot
  move again. We added a debounce and made *ready* stay on once reached.
- *False people.* Chairs or posters (often about 3 body points) made the
  robot drive there and say "Found you", then search again. Now a person
  needs face and shoulders or 5 points; a possible person is only looked at (turn and tilt) until
  seen for 1.5 s without a break, and skipped after 4 s.
- *Lost after driving back.* The view changed and the robot searched from
  scratch. A person seen again within 10 s is now taken back at once.
- *Robot kept moving after Ctrl+C.* ROS's default signal handler shut down
  the node before the stop command could be sent; the nodes now handle
  Ctrl+C themselves and send a zero speed first.
- *Gestures confused with the exercise, or false stops.* Gestures are
  ignored while the arms are raised and must be held for 2 s.
- *Slow voice.* Loading the voice for every sentence delayed the feedback,
  so one Piper process stays running.
- *Network load.* All MediaPipe processing runs on the laptop; only
  compressed images cross the Wi-Fi.


## 3. Proof-of-concept guidelines

### 3.1 Installation

**Laptop** (tested on macOS, Apple Silicon, ROS 2 Jazzy in `~/ros_ws`):

1. Clone the [repository](https://github.com/nembrinj/protofablab) and copy
   the three packages in `src/` into `~/ros_ws/src/`:
   ```bash
   git clone https://github.com/nembrinj/protofablab.git ~/protofablab
   cp -r ~/protofablab/2026/projects/Group_102/src/{adaptive_training_assistance,adaptive_training_assistant_msgs,lidar_person_detection} ~/ros_ws/src/
   ```
2. Install the requirements (mediapipe, opencv, numpy, bleak):
   ```bash
   cd ~/ros_ws && pixi run pip install -r ~/protofablab/2026/projects/Group_102/requirements.txt
   ```
3. Build:
   ```bash
   cd ~/ros_ws && pixi run colcon build --merge-install --packages-select adaptive_training_assistant_msgs lidar_person_detection adaptive_training_assistance
   ```

The MediaPipe models are downloaded automatically on the first start
(to `~/.cache/adaptive_training_assistant/`).

**Node-RED** (installed as in the course instructions): import
[src/node_red/training_dashboard_flows.json](src/node_red/training_dashboard_flows.json)
(menu → Import) and deploy.

**Robot (Raspberry Pi)**: everything is already installed on the Group 102
robot (ROS 2 Jazzy, camera, Piper voice, Bluetooth speaker). One launch file
starts the robot, camera, LiDAR and voice (3.2, step 1).

**ESP32**: the Group 102 ESP32 already has
[servo_udp.ino](src/esp32/servo_udp/servo_udp.ino) uploaded (servo signal on
pin 6). Put its IP (Serial Monitor) in `SERVO_IP` in `servo_tilt_node.py`
before building. It turns on with the robot (3.2, step 2).

### 3.2 Run instructions

Here is the full order, one terminal for each step. Every device must be on
the same Wi-Fi. `ROS_DOMAIN_ID=102` is already set on the laptop, in
`~/.zshrc` and `pixi.toml`. Each laptop command is one line: it enters the
pixi environment, loads the workspace and starts the node.

**On another Wi-Fi**, change:
- *ESP32:* the Wi-Fi name and password in `servo_udp.ino` (upload it again
  from the Arduino IDE), then its new IP (Serial Monitor) in `SERVO_IP` in
  `servo_tilt_node.py`, and rebuild.
- *Pi:* connect it to the new Wi-Fi and use its new IP in the `ssh` command.
- *Laptop:* only join the same Wi-Fi. rosbridge and Node-RED run on the
  laptop (`localhost`), so nothing else changes.

#### 1. Robot (on the Pi)

**Terminal 1:** connect to the robot:
```bash
ssh ubuntu@<robot-ip>
```
Start the robot, camera, LiDAR and voice:
```bash
ros2 launch turtlebot3_bringup usbcam_robot.launch.py usb_port:=/dev/ttyACM1
```
This also starts the voice node (`voice_feedback_node.py`, Piper), so
you **don't need a separate terminal for the voice**. Wait until you see
`Voice Feedback Node started` and `diff_drive_controller]: Run!`.

#### 2. ESP32 (servo)

Nothing to start: the ESP32 is plugged into the Raspberry Pi, so it turns on
with the robot and connects to the configured Wi-Fi on its own.

#### 3. rosbridge (laptop)

**Terminal 2:**
```bash
cd ~/ros_ws && pixi run zsh -c 'source install/setup.zsh && ros2 launch rosbridge_server rosbridge_websocket_launch.xml'
```

#### 4. Node-RED (laptop)

**Terminal 3:**
```bash
node-red
```
Then open http://127.0.0.1:1880/adaptive-training in your browser.

#### 5. The assistant (laptop)

**Terminal 4:**
```bash
cd ~/ros_ws && pixi run zsh -c 'source install/setup.zsh && ros2 launch adaptive_training_assistance training_assistant.launch.py'
```
This starts all the laptop nodes: person detection, servo, robot base, LiDAR
distance, repetition counter, gestures, training logic and the
Polar heart-rate strap. You should see a `... started` line from each one.

#### 6. Optional: simulated heart rate (only without the Polar strap)

**Terminal 5:**
```bash
cd ~/ros_ws && pixi run zsh -c 'source install/setup.zsh && ros2 run adaptive_training_assistance heart_rate_sim'
```
Use this **only if you're not wearing the strap**. If the strap is connected
too, both send heart rates and the values get mixed up. It sends
`HEART_RATE` (70 bpm) every second. To try another value, change
`HEART_RATE` in `heart_rate_sim_node.py`, rebuild and restart it.

#### Using it

1. **History page:** set the sets, repetitions, heart-rate limits, break,
   feedback level and voice, then press **Save**.
2. **Live page:** press **Start**. The robot looks for you, lines up at 1.3 m
   and turns **READY**.
3. Hold **👍** for 2 seconds to start. Do the arm raises. Hold **👎** for 2 seconds
   to stop early.
4. **Stop** on the dashboard ends the session.

#### Stopping

Press Ctrl+C in every terminal, starting with Terminal 4 so the robot stops
moving, and finishing with the Pi.

### 3.3 Code structure

```
Group_102/
├── Readme.md                     this report
├── requirements.txt              Python packages (MediaPipe, OpenCV, bleak)
├── docs/
│   ├── software.md               nodes, topics and messages in detail
│   ├── images/                   diagrams, printed parts (GIF)
│   ├── presentations/            proposal, midterm and final slides
│   ├── deliverables.md           timeline and owners
│   └── journal.csv               work journal
├── models/                       3D-printed parts (.stl)
└── src/
    ├── adaptive_training_assistance/            ROS 2 package
    │   ├── launch/training_assistant.launch.py
    │   └── adaptive_training_assistance/        one file per node (*_node.py)
    ├── adaptive_training_assistant_msgs/        PersonPosition.msg, PoseLandmarks.msg
    ├── lidar_person_detection/                  LiDAR leg detection
    ├── node_red/training_dashboard_flows.json   Node-RED dashboard
    └── esp32/                                   servo_udp (servo over Wi-Fi)
```

## 4. Video and images

All demos (robot and dashboard side by side, in sync): [YouTube playlist](https://www.youtube.com/playlist?list=PLV8QhjyoBzpM)

| Video | Shows |
|---|---|
| [1. Voice selection and training history](https://youtu.be/TusQ4V6ZNTI) | Voice and speed chosen by the trainer; settings and history |
| [2. Finding the user, detailed feedback](https://youtu.be/sg-qYplo9jQ) | Search, centring, 1.3 m distance; a set with detailed feedback |
| [3. Feedback levels, resting before a set](https://youtu.be/o_uMtJmVqP0) | Moderate and minimal feedback; "rest a little longer" |
| [4. Heart rate does not rise](https://youtu.be/HCKSaxq1Deg) | The set ends with a break |
| [5. Heart rate rises too fast](https://youtu.be/2MTrwO3LGIo) | Warning, the set goes on |
| [6. Heart rate too low](https://youtu.be/RODXmvAFqKo) | Emergency alert (simulated ambulance call) |

<!-- TODO: add the short showcase video of the final system  and the photos referenced above. -->

## 5. AI attribution

**Project:** [AIA HAb SeCeNc Hin R Claude Code, ChatGPT v1.0](https://aiattribution.github.io/statements/AIA-HAb-SeCeNc-Hin-R-?model=Claude%20Code%2C%20ChatGPT-v1.0)

An even blend of human and AI work. AI was a support tool when prompted,
mostly for the code and the exercise-recognition logic. The hardware,
connections, environment setup, troubleshooting, tuning the behaviour
(parameters, new gestures) and real tests were mainly ours. We reviewed
all AI output.

**Report:** [AIA PAI SeCeNc Hin R Claude Code v1.0](https://aiattribution.github.io/statements/AIA-PAI-SeCeNc-Hin-R-?model=Claude%20Code-v1.0)

Primarily AI-generated. We asked Claude Code to inspect the whole project
and write an overview, with stylistic edits, content edits and new content.
We then reviewed, corrected and adapted it to our needs.
