# Software details

[← Back to the report](../Readme.md)

All nodes are in
[`src/adaptive_training_assistance/adaptive_training_assistance/`](../src/adaptive_training_assistance/adaptive_training_assistance/).
Each node keeps its tuning values as constants at the top of its file;
change them and rebuild. Shared helpers (start/stop, QoS, MediaPipe model
download) are in `common.py`. The LiDAR leg detection is in
[`src/lidar_person_detection`](../src/lidar_person_detection/).

## Nodes

| Node (file) | Runs on | Subscribes | Publishes |
|---|---|---|---|
| `person_detection` | Laptop | `/image_raw/compressed` | `/person/position`, `/person/landmarks`, `/person/preview/compressed` |
| `lidar_distance` | Laptop | `/scan`, `/person/position` | `/person/lidar_distance` |
| `robot_base` | Laptop | `/person/position`, `/person/lidar_distance`, `/odom`, `/training/status`, `/training/enable`, `/servo/aligned`, `/servo/scan_complete` | `/cmd_vel`, `/person/ready`, `/servo/search_enable` |
| `servo_tilt` | Laptop | `/person/position`, `/training/status`, `/training/enable`, `/servo/search_enable` | UDP → ESP32 (port 4210), `/servo/aligned`, `/servo/scan_complete` |
| `gesture` | Laptop | `/image_raw/compressed`, `/training/status`, `/exercise/feedback` | `/gesture` |
| `exercise_counter` | Laptop | `/person/landmarks`, `/exercise/enable` | `/exercise/rep_event`, `/exercise/feedback` |
| `training_logic` | Laptop | `/person/position`, `/person/ready`, `/gesture`, `/exercise/rep_event`, `/heart_rate`, `/training/settings`, `/training/enable` | `/training/status`, `/training/feedback`, `/training/set`, `/training/voice`, `/exercise/enable`, `/training/emergency` |
| `heart_rate` | Laptop | Polar H10 (Bluetooth LE) | `/heart_rate` |
| `heart_rate_sim` | Laptop | constant `HEART_RATE` | `/heart_rate` |
| `voice_feedback` | Pi | `/training/feedback`, `/training/voice` | sound (Piper → PulseAudio → Bluetooth speaker) |
| Node-RED (via rosbridge) | Laptop | `/training/status`, `/training/feedback`, `/training/set`, `/training/emergency`, `/exercise/rep_event`, `/heart_rate`, `/person/preview/compressed` | `/training/settings`, `/training/enable` |

## Topics

Topics marked **(latched)** use `TRANSIENT_LOCAL` durability: a node that
starts later still receives the last value. Topics marked **(best effort)**
(camera and LiDAR) use `BEST_EFFORT` with depth 1, so only the newest image
or scan is processed. All others are reliable, without history.

| Topic | Type | Content |
|---|---|---|
| `/image_raw/compressed` | `sensor_msgs/CompressedImage` *(best effort)* | Camera image (JPEG) from the Pi |
| `/scan` | `sensor_msgs/LaserScan` *(best effort)* | LiDAR scan from the Pi |
| `/person/position` | `PersonPosition` (custom) | `person_detected`, `upper_body_detected`, tracking point `x, y` (0–1) |
| `/person/landmarks` | `PoseLandmarks` (custom) | `x[]`, `y[]`, `visibility[]` of the 33 MediaPipe landmarks |
| `/person/preview/compressed` | `sensor_msgs/CompressedImage` | Camera image with the landmarks drawn, for the dashboard |
| `/person/lidar_distance` | `std_msgs/Float32` | Distance to the user's legs in m (−1 = no person found) |
| `/person/ready` | `std_msgs/Bool` *(latched)* | Centred, servo aligned and at the right distance |
| `/servo/search_enable` | `std_msgs/Bool` *(latched)* | robot_base asks for an up/down sweep |
| `/servo/scan_complete` | `std_msgs/Bool` *(latched)* | The sweep is finished |
| `/servo/aligned` | `std_msgs/Bool` *(latched)* | The shoulders are at the vertical centre |
| `/cmd_vel` | `geometry_msgs/TwistStamped` | Wheel speeds |
| `/odom` | `nav_msgs/Odometry` | Robot heading, used for the search turns |
| `/gesture` | `std_msgs/String` | `"start"` (👍) or `"stop"` (👎) |
| `/exercise/enable` | `std_msgs/Bool` | Counting on/off |
| `/exercise/rep_event` | `std_msgs/String` (JSON) | `{"repetitions", "repetition_duration_seconds", "pace_reps_per_minute", "exercise_duration_seconds"}` |
| `/exercise/feedback` | `std_msgs/String` | `"Arms raised"` etc. (used by `gesture` to ignore the exercise) |
| `/heart_rate` | `std_msgs/Float32` | Heart rate in bpm, about once per second |
| `/training/enable` | `std_msgs/Bool` *(latched)* | Start / Stop of the session from the dashboard; `training_logic`, `robot_base` and `servo_tilt` then forget the person, so every Start begins with a search |
| `/training/settings` | `std_msgs/String` (JSON, *latched*) | Trainer settings, e.g. `{"exercise": "arm_raises", "sets": 3, "target_repetitions": 10, "break_seconds": 60, "start_below_heart_rate": 100, "max_heart_rate": 150, "slow_rise_at_half": 5, "fast_rise_at_half": 30, "feedback_level": 2, "voice": "en_US-amy-low", "voice_speed": 0.85}` |
| `/training/status` | `std_msgs/String` *(latched)* | `WAITING`, `SEARCHING`, `CENTERING`, `READY`, `IN_PROGRESS`, `FINISHED` |
| `/training/set` | `std_msgs/String` *(latched)* | Current set, e.g. `"2/3"` |
| `/training/emergency` | `std_msgs/String` *(latched)* | Emergency alert text, `""` when there is none |
| `/training/feedback` | `std_msgs/String` | The sentence to speak |
| `/training/voice` | `std_msgs/String` (JSON, *latched*) | Piper voice and speed for the Pi, e.g. `{"voice": "en_US-ryan-low", "length_scale": 1.0}` |

## Main algorithms

**Tracking point** (`person_detection`). The midpoint of the two
shoulders, used only when both shoulders and the nose are visible
(visibility ≥ 0.8), smoothed with an exponential filter (α = 0.35). Before
that, the average of the visible body points helps to find the person.
Face and both shoulders always count as a person (often the only clear
points from the floor); otherwise fewer than 5 visible body points is not a
person (`MIN_VISIBLE_LANDMARKS`): chairs and posters often get about 3.

**Distance** (`lidar_distance`, using `lidar_person_detection`). The scan is
limited to the camera's side, ±35° and 0.12–4 m. Neighbouring points closer than 0.15 m form a cluster; clusters of
leg size become leg candidates, and two legs 0.12–0.65 m apart become a
person. The person closest (within 15°) to the camera's direction is used,
so a chair or a table next to the user is ignored.

**Search** (`robot_base` + `servo_tilt`). The robot stands still while the
camera sweeps 70°→130°→70° (8°/s), then turns ~30° (0.2 rad/s, odometry).
Repeat until a person appears.

**Positioning** (`robot_base` + `servo_tilt`). Constant slow speeds. The
robot turns at 0.05 rad/s until the shoulders are centred (±0.05) and drives
at 0.05 m/s to 1.3 m (±0.15 m, LiDAR), only while the shoulders stay near the
centre; with only the legs in view and too close, it backs away. The servo
tilts at 3°/s to keep the shoulders centred (±0.07), and tilts up if only the
legs are seen. Without a LiDAR distance the robot only turns. *Ready* turns
on after 0.5 s within all tolerances and stays on until the person is lost
for 2 s.

**Repetition counting** (`exercise_counter`). Two thresholds with
hysteresis on the wrist height relative to the shoulder: *up* when both
wrists are 0.08 above the shoulders, *down* when they are back below
shoulder − 0.02. Up then down = one repetition.

**Session end** (`training_logic`). Stop, or the last set, ends the session
with a short spoken summary: sets, total repetitions, exercise time and the
peak heart rate during the sets. A Stop during a set says the set's result
first ("Okay, we'll stop here. You did N repetitions…"), which the
dashboard's History page uses to record the set.

**Finding the person** (`PersonConfirmation` in `common.py`, used by
`robot_base`, `servo_tilt` and `training_logic`). A detection is first only a
*possible* person: the robot turns and the servo tilts to centre it, without
driving or talking. It becomes the person after 1.5 s without a gap longer
than 0.5 s (`PERSON_CONFIRM_SECONDS`, `PERSON_GAP_SECONDS`); only then the
robot drives to it and says "Found you…" (CENTERING). A possible person not
confirmed within 4 s is skipped for 5 s and the search goes on
(`POSSIBLE_TIMEOUT_SECONDS`, `SKIP_SECONDS`). A confirmed person stays
confirmed until lost for 2 s; seen again within 10 s, it is taken back at
once (`REFIND_SECONDS`), e.g. after the robot drove back and lost the view.

**Gestures** (`gesture`). Thumbs up / down must be recognised (score ≥ 0.5)
for 2 s; gaps shorter than 0.6 s don't restart the hold. A gesture fires
once and must be released before it can fire again.

**Heart-rate checks** (`training_logic`).

| When | Condition | Result |
|---|---|---|
| Before a set (👍) | heart rate ≥ *Start below* | Set does not start, user is asked to rest |
| At 50 % of the target | rise < *slow rise* | "Your heart rate isn't going up as expected" → the set ends, a break of *break length*, then the next set |
| At 50 % of the target | rise > *fast rise* | Warning, the user may continue or stop with 👎 |
| Any reading | heart rate > *maximum* | Warning (once per set) |
| Any time in a session | below 40 bpm for 10 s in a row (`EMERGENCY_HEART_RATE`, `EMERGENCY_SECONDS`) | Emergency: the session stops, the robot says it is calling an ambulance and the dashboard shows a red alert until Start or Stop. An interrupted set is saved in the History as *Emergency*, without a suggestion for next time. The call is **simulated**: no phone call is made (a real system would call 144 here). 0 bpm (strap without contact) is ignored |

## Node-RED dashboard

Flow: [src/node_red/training_dashboard_flows.json](../src/node_red/training_dashboard_flows.json).
It connects to rosbridge at `ws://localhost:9090`.

- **Live page**: camera preview, Start/Stop, repetitions/target, set, heart
  rate (value and chart), state, spoken feedback, feedback level, and a red
  emergency alert when `/training/emergency` is not empty.
- **History page**: trainer settings (saved to `training_settings.json` and
  published on `/training/settings`): exercise (dropdown, only arm raises so
  far), sets, repetitions, break length, heart-rate limits, and the voice and
  speed (picking one makes the robot say a test sentence right away). Also a
  suggestion for the next session and the list of finished sets (saved to
  `training_history.json`).

## Voice on the Pi

`voice_feedback_node.py` starts Piper once and pipes its raw audio into
`pacat` (PulseAudio), so each sentence starts without loading the voice
again. Voices (`.onnx` + `.onnx.json`) are in `~/piper`: Amy, Lessac, Ryan
(US) and Alan (British). When `/training/voice` changes, Piper is restarted
with the new voice and speed; if Piper fails, `espeak-ng` is used instead.
