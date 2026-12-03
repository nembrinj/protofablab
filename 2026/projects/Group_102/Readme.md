# Adaptive Training Assistant

A TurtleBot3 that coaches arm-raise exercises. It finds the user, stands in
front of them, counts repetitions, checks the heart rate and speaks short
feedback. A Node-RED dashboard shows the camera and the numbers, and the
trainer sets the limits there.

## How a session works

1. The user presses **Start** on the dashboard.
2. The robot finds the user and stands about 1.3 m away.
3. **👍** starts a set (only if the heart rate is below *Start below*).
4. The robot counts the arm raises. In the middle of the set it checks the
   heart rate: too low a rise → break, too fast → warning.
5. **👎** or the target repetitions end the set. Then 👍 for the next set.
6. After the last set: *"Session complete."* **Stop** ends the session any time.

## Hardware

- TurtleBot3 Burger with a USB camera at the back
- Camera tilt servo on an ESP32 (plugged into the Pi's USB)
- Polar H10 heart-rate strap, connected to the **Mac** over Bluetooth
- Bluetooth speaker, connected to the **robot**

All ROS nodes run on the Mac. Everything must be on the same Wi-Fi, with
`ROS_DOMAIN_ID=102`.

## Run it

One terminal per step.

**1. Robot** (on the Pi)

``` bash
ssh ubuntu@<Pi IP>
export ROS_DOMAIN_ID=102
ros2 launch turtlebot3_bringup usbcam_robot.launch.py usb_port:=/dev/ttyACM1
```

**2. Build** (Mac, only after a code change)

``` bash
cd ~/ros_ws && pixi shell
colcon build --merge-install --packages-select adaptive_training_assistant_msgs adaptive-trainning-assistance
```

**3. rosbridge** (Mac)

``` bash
cd ~/ros_ws && pixi shell
source install/setup.zsh
ros2 launch rosbridge_server rosbridge_websocket_launch.xml
```

**4. Node-RED** (Mac)

``` bash
node-red
```

Open <http://127.0.0.1:1880/adaptive-training>.

**5. The assistant** (Mac)

``` bash
cd ~/ros_ws && pixi shell
source install/setup.zsh
ros2 launch adaptive-trainning-assistance training_assistant.launch.py
```

**6. Heart rate without the strap** (Mac, optional)

``` bash
cd ~/ros_ws && pixi shell
source install/setup.zsh
ros2 run adaptive-trainning-assistance heart_rate_sim
```

You can change the simulated heart rate at the top of `heart_rate_sim_node.py`.

**7. Train**

- Trainer: *History* page → set the limits → **Save**.
- User: *Live* page → **Start** → 👍 to start a set, 👎 to end it.

## Dashboard

- **Live:** camera, Start / Stop, repetitions / target, set, heart rate,
  state, spoken feedback, feedback level, charts.
- **History:** trainer settings (sets, repetitions, *Start below*, maximum
  heart rate, middle-of-set limits), a suggestion for next time, and every
  saved set.

## Feedback levels

The trainer chooses how much the robot talks (Live page). Heart-rate
warnings are always spoken.

| Messages | Detailed | Moderate | Minimal |
|----------|:---:|:---:|:---:|
| Heart-rate breaks and warnings | ✔ | ✔ | ✔ |
| Start, end, instructions | ✔ | ✔ | ✔ |
| Halfway | ✔ | ✔ | – |
| After every repetition | ✔ | – | – |

## Architecture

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

## Nodes

| Node | What it does |
|------|--------------|
| `person_detection` | Finds the person and their pose in the camera image |
| `robot_base` | Drives the robot: search, centre the person, keep the distance |
| `servo_tilt` / `servo_driver` | Tilts the camera, sends the angle to the ESP32 |
| `gesture` | 👍 / 👎 |
| `exercise_counter` | Counts the arm raises |
| `training_logic` | Sessions, sets, heart-rate checks, spoken feedback |
| `heart_rate` | Polar strap (Bluetooth) |
| `heart_rate_sim` | Simulated heart rate, for testing |
| `voice_feedback` | Speaks the feedback (on the Pi) |

## Repository

```
docs/      presentations, videos, journal, deliverables
models/    3D-printed parts
src/
  adaptive_training_assistant/   ROS 2 package and messages
  node_red/                      dashboard flow
  sketch_nov4b/                  ESP32 servo sketch
```
