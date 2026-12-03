# Adaptive Training Assistant

A TurtleBot3 that acts as a personal exercise coach. It finds the user,
positions itself in front of them, counts their repetitions, watches their
heart rate and gives short spoken feedback. A Node-RED dashboard shows the
camera and the live numbers, lets the trainer set the limits, and keeps the
training history.

## What it does

1. The user presses **Start** on the dashboard. This begins a **session**
   of several **sets**.
2. The robot **finds the user** (camera sweeps up and down, the robot turns
   ~30° at a time) and **positions itself** about 1.3 m away, with the upper
   body centred.
3. **👍 (held 1 s) starts a set**, if the heart rate is low enough
   (*Start below*); otherwise the robot asks the user to rest a bit more.
4. During the set it **counts arm raises** (both arms above the shoulders
   and back down), the time per repetition and the pace.
5. **In the middle of the set** it checks how much the heart rate went up:
   too little ends the set with a break, too much only warns the user.
   Above the maximum heart rate it also warns (the set goes on).
6. **👎, the target repetitions or a break end the set.** The robot says the
   result, e.g. *"Target reached! You did 10 repetitions in 40 seconds. Set
   1 of 3 done."*, then waits for 👍 for the next set.
7. After the last set: *"Session complete. Well done!"* **Stop** on the
   dashboard ends the whole session at any time.

## Hardware

| Part | Role |
|------|------|
| TurtleBot3 Burger (Raspberry Pi) | Mobile base, odometry |
| USB camera at the **back** of the robot | Person, pose and gesture detection |
| SG90 servo + ESP32 (UDP over Wi-Fi) | Tilts the camera up/down |
| 3D-printed parts (`models/`) | Camera holder, camera pivot support, servo mount |
| Polar H10 heart-rate chest strap (Bluetooth LE) | Heart rate, read on the Mac |
| Bluetooth speaker, paired with the Raspberry Pi | Speaks the feedback (`espeak-ng`) |

All processing (MediaPipe, ROS nodes) runs on a Mac; the robot streams the
camera, drives the wheels and speaks.

## Run it

All devices on the **same Wi-Fi/hotspot**, all with `ROS_DOMAIN_ID=102`
(already set in the Pixi environment on the Mac). One terminal per step.

The IP addresses change with the network. Find the Pi's with `hostname -I`
(on the Pi) and the ESP32's in the Arduino Serial Monitor, and put the
ESP32's in `SERVO_IP` in `servo_driver_node.py`.

### First time only

On the Mac:

``` bash
cd ~/ros_ws
pixi add ros-jazzy-rosbridge-suite
pixi add --pypi bleak
```

In Node-RED (*Manage palette*): `@flowfuse/node-red-dashboard` and
`node-red-contrib-ros2-suite`, then import
`src/node_red/training_dashboard_flows.json`. On macOS the terminal needs
Bluetooth permission (for the Polar strap). The MediaPipe models are
downloaded on the first run.

On the Pi: `sudo apt install espeak-ng` and pair the Bluetooth speaker.

### Every time

**0. Before you start.** Robot battery charged and switched on. ESP32
plugged into the Pi's USB (it only takes power from there). Bluetooth
speaker on. Polar strap on (or use the simulator in step 6).

**1. Robot** (Pi: wheels, LiDAR, camera and voice):

``` bash
ssh ubuntu@<Pi IP>
export ROS_DOMAIN_ID=102
ros2 launch turtlebot3_bringup usbcam_robot.launch.py usb_port:=/dev/ttyACM1
```

The ESP32 is on `/dev/ttyACM0`, so the wheels are on `ttyACM1`. The
Bluetooth speaker must be connected to the robot.

**2. Build** (Mac, only after a code change):

``` bash
cd ~/ros_ws && pixi shell
colcon build --merge-install --packages-select adaptive_training_assistant_msgs adaptive-trainning-assistance
```

The package name keeps the spelling `trainning`. Edit the files in
`~/ros_ws/src`, or copy them there from this repository first.

**3. rosbridge** (Mac, for Node-RED):

``` bash
cd ~/ros_ws && pixi shell
source install/setup.zsh
ros2 launch rosbridge_server rosbridge_websocket_launch.xml
```

**4. Node-RED** (Mac):

``` bash
node-red
```

Open <http://127.0.0.1:1880/adaptive-training> (from a phone:
`http://<Mac IP>:1880/adaptive-training`; the Mac IP is
`ipconfig getifaddr en0`).

**5. The assistant** (Mac):

``` bash
cd ~/ros_ws && pixi shell
source install/setup.zsh
ros2 launch adaptive-trainning-assistance training_assistant.launch.py
```

The robot says *"Press Start when you are ready."* and stays still.

**6. Heart rate.**

- **With the Polar strap:** the strap connects to the **Mac** over
  Bluetooth (not to the robot). Nothing to start: the launch in step 5
  already runs `heart_rate`, which connects after ~10 s (*"Connected to
  Polar …"*). Turn Bluetooth on on the Mac.
- **Without the strap:** start the simulated heart rate (Mac, new terminal):

``` bash
cd ~/ros_ws && pixi shell
source install/setup.zsh
ros2 run adaptive-trainning-assistance heart_rate_sim
```

You can change the simulated heart rate at the top of
`heart_rate_sim_node.py`.

**7. Train.**

1. Trainer: *History* page → set the limits → **Save** (can be changed any
   time).
2. User: *Live* page → **Start**.
3. Stand about 1.3 m behind the robot, facing the camera. Wait for
   *"Ready … Thumbs up to start."*
4. 👍 for 1 s → do the arm raises → 👎 for 1 s to end the set (or reach the
   target). Repeat for each set.
5. **Stop** ends the session; **Start** again begins a new one.

To stop everything: Ctrl+C in each terminal.

## Dashboard (Node-RED)

The flow is `src/node_red/training_dashboard_flows.json`; it talks to ROS
through rosbridge (`ws://localhost:9090`).

**Live page** (fits on one screen): the camera image with the detected
pose; **Start / Stop**; repetitions against the target (e.g. *3 / 10*),
duration, pace, last repetition, heart rate, set (e.g. *2 / 3*), state and
the last spoken sentence; the feedback level; repetition and heart-rate
charts.

**History page:**

- **Trainer settings:** sets per session, repetitions per set, *Start below*
  and maximum heart rate, and the middle-of-set check (*too low: below* →
  break, *too fast: above* → warning). *Save* sends them to `training_logic`
  on `/training/settings` and stores them in
  `~/.node-red/training_settings.json`. New repetitions apply from the next
  set, a new number of sets from the next session.
- **Suggestion:** after each set, the peak heart rate as a share of the
  maximum gives a zone and a suggestion for next time (sets, repetitions,
  rest); *Use N sets of M* sets it.
- **Previous sessions:** every set is saved automatically to
  `~/.node-red/training_history.json`: result (completed / stopped / break),
  repetitions, duration, average and peak heart rate, pace.

## How it works

### Session flow

```
WAITING ──Start──> SEARCHING ──person seen──> CENTERING ──centred + 1.3 m──> READY
                       ▲                                                      │ 👍 (heart rate below Start below)
                       └──────────── person lost > 2 s ────────────           ▼
                                        FINISHED <──👎 / target / break── IN_PROGRESS
                                        (one set done; 5 s, then READY for the next set,
                                         or WAITING after the last set)
Stop (any time) ──> WAITING
```

In `WAITING`, `READY`, `IN_PROGRESS` and `FINISHED` the robot and the
camera do not move. `READY` stays on while the person is visible and only
ends when they are lost for 2 s.

### Nodes

Eight nodes run on the Mac (one launch file); the voice node runs on the Pi.

``` mermaid
flowchart LR
    CAM["Camera (Pi)"] -->|/image_raw/compressed| PD["person_detection"]
    CAM --> GEST["gesture"]
    ODOM["Odometry (Pi)"] -->|/odom| BASE["robot_base"]
    PD -->|/person/position| BASE
    PD -->|/person/position| TILT["servo_tilt"]
    PD -->|/person/landmarks| EX["exercise_counter"]
    BASE -->|/cmd_vel| WHEELS["Wheels (Pi)"]
    BASE <-->|search / aligned| TILT
    TILT -->|/servo/angle| DRV["servo_driver"] -->|UDP| ESP["ESP32 servo"]
    BASE -->|/person/ready| LOGIC["training_logic"]
    GEST -->|/gesture| LOGIC
    EX -->|/exercise/rep_event| LOGIC
    HR["heart_rate (Polar)"] -->|/heart_rate| LOGIC
    LOGIC -->|/training/feedback| VOICE["voice_feedback (Pi, speaker)"]
    LOGIC <-->|status, feedback, set / settings, Start-Stop| NR["Node-RED (rosbridge)"]
```

| Node | What it does |
|------|--------------|
| `person_detection` | MediaPipe Pose. Publishes the shoulder midpoint and width (`/person/position`), the 33 landmarks (`/person/landmarks`) and the annotated camera image for the dashboard. |
| `robot_base` | Drives the wheels: circular search, turning to centre the person, driving to the target distance. Publishes `/person/ready` and `/person/distance`. |
| `servo_tilt` | Decides the camera angle: keeps the shoulders at the image centre and sweeps 70°–100° during a search. |
| `servo_driver` | Sends the angle to the ESP32 over UDP; the ESP32 only moves the servo. |
| `gesture` | MediaPipe Gesture Recognizer, only in `READY` and `IN_PROGRESS`: 👍 = start, 👎 = stop, held 1 s. |
| `exercise_counter` | Counts arm raises while enabled; one JSON `/exercise/rep_event` per repetition (count, time, pace). |
| `training_logic` | Session, sets, heart-rate checks and the spoken feedback. In: `/training/settings`, `/training/enable` (Start/Stop). Out: `/training/status`, `/training/feedback`, `/training/set`. |
| `heart_rate` | Reads the Polar strap over Bluetooth and publishes `/heart_rate` (bpm). |
| `heart_rate_sim` | Test only, started on its own: publishes a rising `/heart_rate`. |
| `voice_feedback` | On the Pi: speaks every `/training/feedback` sentence with `espeak-ng`. |

Custom messages (`adaptive_training_assistant_msgs`): `PersonPosition` and
`PoseLandmarks`.

### Heart-rate checks

The trainer sets the limits on the dashboard; the values below are the
start values. All checks are skipped if no heart rate arrived in the last
5 s.

| When | Check | Result |
|------|-------|--------|
| On 👍 | above *Start below* (100 bpm) | The set does not start: *"Heart rate 128. Rest a bit more, then thumbs up."* |
| Middle of the set | rise since the set started below *too low* (5 bpm) | The set ends with a break: *"Heart rate not rising. Take a short break."* |
| Middle of the set | rise above *too fast* (30 bpm) | Warning, the set goes on: *"Heart rate rising fast. Be careful. Thumbs down to stop."* |
| Middle of the set | in between | *"Great work! Halfway! 5 to go."* |
| Any time in the set | above the maximum (150 bpm), once per set | Warning, the set goes on: *"Heart rate very high. Be careful. Thumbs down to stop."* |

### Feedback levels

Chosen on the Live page. Heart-rate warnings are **always** spoken.

| Messages | Detailed | Moderate | Minimal |
|----------|:---:|:---:|:---:|
| Heart-rate breaks and warnings | ✔ | ✔ | ✔ |
| Start, end, instructions | ✔ | ✔ | ✔ |
| Halfway | ✔ | ✔ | – |
| After every repetition | ✔ | – | – |

### Technical points

- **Distance without a depth camera:** from the shoulder width in the image
  (0.38 m average shoulders, 60° field of view); readings outside 0.4–4 m
  are ignored.
- **Back-facing camera:** driving away from the person is a forward command
  (`LINEAR_DIRECTION = -1`).
- **Stable decisions:** smoothed tracking, deadbands, a gesture must be held
  1 s, `READY` stays on through short detection gaps (hotspot delays).
- **Servo limits in one place:** `servo_tilt` sends an angle, so the limits
  exist only there; if messages stop, the servo stays where it is.
- **Safe stopping:** Ctrl+C sends a stop to the wheels first; without
  odometry for 0.5 s the robot stops.

## Settings

Constants at the top of each node file; rebuild after a change.

| File | Main settings |
|------|---------------|
| `robot_base_node.py` | `TARGET_DISTANCE_M` (1.3 m) ± `DISTANCE_TOLERANCE_M` (0.15 m); `SHOULDER_WIDTH_M`; `LINEAR_DIRECTION`; `SEARCH_STEP` (≈ 30°); speeds |
| `servo_tilt_node.py` | `SERVO_MIN_ANGLE` / `SERVO_MAX_ANGLE` / `INITIAL_SERVO_ANGLE` (45° / 100° / 70°); `SEARCH_MIN_ANGLE` |
| `training_logic_node.py` | Start values only (the trainer sets them on the dashboard); `EXERCISE_NAME`, `EXERCISE_DESCRIPTION` |
| `heart_rate_node.py` | `DEVICE_NAME` (`Polar`) |
| `heart_rate_sim_node.py` | `START_HEART_RATE`, `RISE_PER_SECOND` |
| `gesture_node.py` | `MIN_SCORE`, `HOLD_SECONDS` |
| `servo_driver_node.py` | `SERVO_IP`, `SERVO_PORT` of the ESP32 |

## Repository

```
Readme.md
docs/              presentations, demo videos, journal, deliverables, materials
models/            3D-printed parts (STL)
requirements.txt   Python packages (MediaPipe, OpenCV, NumPy, bleak)
src/
  adaptive_training_assistant/src/
    adaptive-trainning-assistance_msg/   custom messages
    adaptive_training_assistance/        the nodes and the launch file
  node_red/        Node-RED flow
  sketch_nov4b/    ESP32 servo sketch (receives the angle over UDP)
```

## Next steps

- Use the saved history for the heart-rate limits instead of setting them
  by hand.
