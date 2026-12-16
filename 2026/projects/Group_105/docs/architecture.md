# Architecture

Status: target design for the final proof of concept, revised on 2026-11-19 after a project session with the professors. Built so far, in [`ros2_ws/`](../ros2_ws/) and [`dashboard/`](../dashboard/): the LiDAR tracker, walks, stops, spoken stop cue, walk summaries, dashboard, and RViz view, and the camera step count, compared with the LiDAR's for each walk; the camera is checked in ROS with test frames and recordings, and ran in the lab with the robot following, without a valid count yet. The [runtime guide](../ros2_ws/README.md) describes the shared environment and launch. Driving-mode LiDAR tracking was checked on one recording ([ADR 5](decisions/0005-follow-the-walker-with-the-odometry.md)); while the robot drives, the session adds up the walker's speed over the floor for the distance, and uses slower walk and stop speeds, for walks at the robot's speed. A first walker follower, and the guard on the robot that stops it when the speed commands stop ([ADR 6](decisions/0006-a-guard-on-the-robot-stops-it.md)), are checked on replays, in a Gazebo simulation with a walking person ([`walk_simulation`](../ros2_ws/src/walk_simulation/README.md)), and since 2026-12-02 on the real robot: the guard's manual test and following runs, with the standing start and the heading held since 2026-12-09, started with `demo.sh` since 2026-12-15. Driving to a spot by itself ([ADR 7](decisions/0007-drive-to-the-spot-with-nav2.md)) is tested in the simulation; the map of the lab is still to be made. Clips and the remaining components below are planned. Decisions are recorded in [`decisions/`](decisions/).

## Overview

The robot films a walking exercise and keeps the camera on the patient's legs. It measures the walk with its LiDAR and the camera, speaks to the patient when something goes wrong, and flags the moments that matter. For each flagged moment, the physiotherapist gets a short clip, the numbers that triggered it, and a short note. A laptop on the same network does the processing.

The patient walks back and forth on a flat path of about 10 m. In this document, a *walk* is one way along the path, from one turn to the next.

The robot gives two outputs:

| For | What | When |
| --- | --- | --- |
| Patient | Spoken feedback from the robot's speaker | During the walk |
| Physiotherapist | Numbers per walk and per session, and for each flagged moment a clip with its numbers and a note, on a dashboard | After each walk and each session |

![System architecture](img/architecture.svg)

## Stages

| Stage | Robot |
| --- | --- |
| 1 | Parked beside the path. Measuring, feedback, flagged moments, clips and the dashboard are built and tested on a robot that does not move. |
| 2 | Drives beside the person, a little ahead, keeping the legs in the picture ([ADR 1](decisions/0001-robot-drives-beside-the-walker.md)) |
| Later | Not in the proof of concept: heart rate from a chest strap, noticing a scream or a fall, a beat to walk to |

## Physical setup

![Walking path setup](img/setup.svg)

- Flat walking path, about 10 m long, with room beside it for the robot (lab floor or a wide hallway).
- Camera on a 3D-printed mount at about knee height, pointing straight to the side.
- Stage 1: the robot is parked about 1.5–2.5 m from the walking line. The camera sees 3–4 m of the path.
- Stage 2: the robot drives parallel to the path, at about the same distance, a little ahead of the person, so the camera sees the legs slightly from the front. It drives forward on one walk and backward on the walk back, so the camera stays on the person's side. While the person turns around, the robot moves a short way, to be a little ahead again.
- The distances are set from tests.

## Session flow

1. **Start**: one command on the laptop starts the robot's part and the laptop's ([ADR 10](decisions/0010-one-command-starts-the-demo.md)). The robot drives to its spot beside the path with Nav2, on a map of the room ([ADR 7](decisions/0007-drive-to-the-spot-with-nav2.md)); until the room has a map, it is placed there by hand. With the robot parked, the tracker learns the scan of the empty room for about 2 seconds; the path must be clear during that time.
2. **Walks**: the patient walks back and forth. The robot records the video, measures each walk, and speaks when the patient stops or slows down. In stage 2 it drives along. How a walk's start, end and stops are noticed: [`walk_session`](../ros2_ws/src/walk_session/README.md#walks-and-stops). With the robot parked, a walk is the part of one way that the LiDAR sees, about 5 m.
3. **Flagged moment**: when a rule below fires, the moment is saved with its time and numbers, and a clip from a few seconds before to a few seconds after is cut from the recording.
4. **End**: after the set number of walks, the session summary and the flagged moments go to the dashboard.

## Components

### Robot (TurtleBot3 Burger, Raspberry Pi)

| Component | Package | Role |
| --- | --- | --- |
| Robot drivers | `turtlebot3_bringup` (existing) | `/scan`, `/odom`, `/cmd_vel`, TF. Starts at boot, as does the guard; the follower, the camera and a recording start with the laptop's `demo.sh` ([ADR 10](decisions/0010-one-command-starts-the-demo.md)) |
| Drive guard | `drive_guard` (ours, built) | Passes the speed commands on to the driver; stops the robot when they stop arriving, when the LiDAR scans stop, or before something in the way; caps the speed ([ADR 6](decisions/0006-a-guard-on-the-robot-stops-it.md)) |
| Walker follower | `walker_follower` (ours, built, stage 2) | While the robot drives, runs here with the tracker in driving mode, so the following does not wait for the Wi-Fi ([ADR 2](decisions/0002-what-runs-on-robot-and-laptop.md)); drives only while the laptop's session runs, and ends after a minute without it. Drives beside the walker, a little ahead: starts when they walk off from beside it, matches their speed, keeps the gap, stops when the walker is lost. Holds its heading along the path with the odometry ([ADR 9](decisions/0009-the-follower-holds-the-heading.md)); the side distance is not kept yet. First run on the robot on 2026-12-02, before the heading was held: stopped 0.3 m ahead of a standing walker, never lost them; its heading turned 40°. With the heading held, on 2026-12-09: within 3.3° |
| Camera driver | `usb_cam` (existing) | Compressed frames from the USB webcam, 10 per second at JPEG quality 70 (about 0.25 MB/s over the Wi-Fi) |
| Audio | `audio_cues` (ours, planned) | Speaks the feedback texts with offline text-to-speech ([ADR 2](decisions/0002-what-runs-on-robot-and-laptop.md)) |

### Laptop (ROS 2 Jazzy, same `ROS_DOMAIN_ID`)

| Component | Package | Role |
| --- | --- | --- |
| LiDAR person tracker | `lidar_person_tracker` (ours, built) | Number of people, position along the path, walking speed, steps. Two modes, chosen by hand: static, robot parked, here or on the robot, compares each scan with the empty room ([ADR 4](decisions/0004-find-the-walker-against-the-empty-room.md)); driving, on the robot with the follower, follows the walker's points from scan to scan with the odometry, leaving out the points of the empty room ([ADR 5](decisions/0005-follow-the-walker-with-the-odometry.md)); checked on one recording |
| Gait monitor | `gait_monitor` (ours, built; checked in ROS with test frames; ran in the lab with the robot following, no valid count yet) | Reuses `walk_analysis` pose adapters, YOLO11n Pose by default ([ADR 11](decisions/0011-the-camera-finds-the-legs-with-yolo.md)); counts a step when the feet are furthest apart, seen from the side; reports usable legs, timestamped steps, cadence, and health |
| Session manager | `walk_session` (ours, built; with the camera, checked in ROS with test frames; ran in the lab with the robot following, no valid camera count yet) | LiDAR defines walks and stops; camera events are compared over the same moving interval, with coverage and optional pause on camera loss. Flagged moments remain planned |
| Cue speaker | `walk_session` (ours, built, stand-in) | Speaks the cues on the laptop until `audio_cues` speaks them on the robot |
| Clip recorder | `clip_recorder` (ours, planned) | Records the camera stream during the session and cuts a clip for each flagged moment |
| Navigation | `drive_to_spot` (ours, built; tested in simulation) | Map of the room with Cartographer, driving to a named spot with Nav2; does not start a drive while another node can drive the robot ([ADR 7](decisions/0007-drive-to-the-spot-with-nav2.md)) |
| MQTT bridge | `session_reporter` (ours, built for walks) | Walk, moment and session summaries as JSON on MQTT |
| Dashboard stack | Docker Compose in [`dashboard/`](../dashboard/) (built; clip web server planned) | Mosquitto, Telegraf, InfluxDB, Grafana, and a web server for the clips ([ADR 3](decisions/0003-mqtt-and-grafana-dashboard.md)) |

Our message types live in the `gait_interfaces` package.

### Simulation (development only)

[`walk_simulation`](../ros2_ws/src/walk_simulation/README.md) takes the place of the robot: the TurtleBot3 in Gazebo with the lab robot's LiDAR, `drive_guard`, and a walker who follows a scenario. The laptop's nodes run unchanged, on simulated time. It only runs on `ROS_DOMAIN_ID` 77, so that it cannot drive the real robot.

## ROS 2 interfaces

Built: `/scan`, `/odom`, `/person/state`, the relearn service, `/session/walk_summary`, `/session/cue`, `/drive_guard/cmd_vel`, `/cmd_vel`, and the RViz outputs. Implemented camera interfaces: `/gait/steps`, `/gait/state`, `/gait/health`, plus optional camera fields in `WalkSummary`; checked in ROS with test frames and recordings, and ran once on the robot, without a valid count yet. The remaining planned interfaces are marked below.

| Topic / action | Type | From → to | Content |
| --- | --- | --- | --- |
| `/scan` | `sensor_msgs/LaserScan` | `turtlebot3_bringup` → `lidar_person_tracker`, Nav2 | LiDAR distances |
| `/odom` | `nav_msgs/Odometry` | `turtlebot3_bringup` → `lidar_person_tracker`, `walker_follower`, Nav2 | Where the robot is, from its wheel turns |
| `/person/state` | `gait_interfaces/PersonState` | `lidar_person_tracker` → `walk_session`, `walker_follower` | Person detected, number of people, position along the path from the robot, walking speed over the floor, steps, and whether the walker is followed with the odometry (driving mode) |
| `/lidar_person_tracker/relearn_background` | `std_srvs/srv/Trigger` | by hand (from `walk_session` later) → `lidar_person_tracker` | Learn the empty room again; called after the robot has parked |
| `/camera/image_raw/compressed` | `sensor_msgs/CompressedImage` | `usb_cam` → `gait_monitor`, `clip_recorder` | JPEG frames, camera timestamps |
| `/gait/steps` | `gait_interfaces/StepEvent` | `gait_monitor` → `walk_session` | Acquisition time of the frame where the feet were furthest apart, detector run/event IDs, foot, that distance in leg lengths (not a probability), algorithm |
| `/gait/state` | `gait_interfaces/GaitState` | `gait_monitor` → `walk_session` | Acquisition time, run, model, algorithm, pose/leg quality, count and rolling cadence |
| `/gait/health` | `std_msgs/String` | `gait_monitor` → diagnostics | Waiting, usable, no pose, unusable legs, stale timestamp, error, or timeout |
| `/session/moment` | `gait_interfaces/Moment` | `walk_session` → `clip_recorder`, `session_reporter` | Time, what happened, the numbers, the note |
| `/session/walk_summary` | `gait_interfaces/WalkSummary` | `walk_session` → `session_reporter` | Per walk: measured or not, duration, steps, steps per minute, stops, speed |
| `/session/cue` | `std_msgs/String` | `walk_session` → `audio_cues`; for now the stand-in `cue_speaker` | *To agree*: text to speak |
| `/lidar_person_tracker/markers` | `visualization_msgs/MarkerArray` | `lidar_person_tracker` → RViz | The watched strip and the walker's points, to watch a session |
| `/walker_follower/markers` | `visualization_msgs/MarkerArray` | `walker_follower` → RViz | Where the walker stands to start the robot, yellow, then green once it is ready |
| `/lidar_person_tracker/panel`, `/walk_session/panel`, `/walker_follower/panel` | `rviz_2d_overlay_msgs/OverlayText` | `lidar_person_tracker`, `walk_session`, `walker_follower` → RViz | Text panels: what the tracker sees, the walk in progress, and what to do to start the robot |
| `/tf_static`: `base_scan` → `walking_path` | `tf2_msgs/TFMessage` | `lidar_person_tracker` → RViz | The LiDAR's frame turned so that x runs along the path, for drawing |
| `/drive_guard/cmd_vel` | `geometry_msgs/TwistStamped` | `walker_follower`, teleop, Nav2 (`drive_to_spot`) → `drive_guard` | Speed commands for the robot; one sender at a time |
| `/cmd_vel` | `geometry_msgs/TwistStamped` | `drive_guard` → `turtlebot3_bringup` | The same commands, guarded |
| `/simulation/walker`, `/simulation/robot`, `/simulation/leg` | `nav_msgs/Odometry` (two), `std_msgs/String` | `walk_simulation` → its report | Simulation only: where the walker and the robot really are, and what the walker is doing |
| `navigate_to_pose` | `nav2_msgs/action/NavigateToPose` | `go_to_spot` (by hand; from `walk_session` later) → Nav2 | The spot beside the path, and back |

## MQTT interface

Broker: Mosquitto on the laptop, port 1883, local network only. Payloads are JSON.

| MQTT topic | When | Payload fields |
| --- | --- | --- |
| `rehab/<patient_id>/walk` | After each walk | `session_id`, `walk`, `duration_s`, `measured`, `steps`, `cadence_spm`, `speed_mps`, `stops` |
| `rehab/<patient_id>/moment` | At each flagged moment | `session_id`, `walk`, `time`, `kind`, `values`, `note`, `clip` (file name) |
| `rehab/<patient_id>/session` | End of session | `session_id`, `walks`, `mean_cadence_spm`, `cadence_drift_spm` (last walk minus first), `total_stops`, `moments` |

Built: the walk messages. Each walk is stored at the time it reaches the broker, on the laptop's clock. `patient_id` is an anonymised ID, never a name.

Walk JSON now also carries `camera_valid`, `camera_coverage`, model and algorithm,
and, when valid, `camera_steps` and `camera_cadence_spm`. Camera counts use the
LiDAR walk's source-time interval, camera cadence the part of its moving time in
which the camera saw the legs (at least half); missing camera numbers are omitted.
The original fields retain their LiDAR meaning. Moment/session messages and clip
URLs remain planned.

## Measurements

| Measurement | Sensor | How | Status |
| --- | --- | --- | --- |
| Position along the path | LiDAR, odometry while driving | Parked: points nearer than the empty room, inside the watched strip ([ADR 4](decisions/0004-find-the-walker-against-the-empty-room.md)). Driving: the points near where the walker should be, in the odom frame, without the points of the empty room ([ADR 5](decisions/0005-follow-the-walker-with-the-odometry.md)) | Built, stage 1; driving checked on one recording |
| Walking speed | LiDAR, odometry while driving | Slope of a line fitted to the positions of the last second, over the floor | Built, stage 1; driving checked on one recording |
| Steps, steps per minute | LiDAR; camera as a second opinion | LiDAR: each time the person's points spread out (feet apart) and close up again (legs passing), while the person moves on along the path ([ADR 4](decisions/0004-find-the-walker-against-the-empty-room.md)). Camera: the moment the feet are furthest apart | Built (LiDAR), stage 1; camera built, not yet checked against a hand count |
| Stop | LiDAR, camera | During a walk, slower than 0.15 m/s (0.08 m/s while the robot drives beside the walker) and no new step for 3 s | Built (LiDAR), stage 1 |

The LiDAR counts the steps: in the replays of the first recordings, each step is visible in the scan, so the step count does not have to wait for the camera. The camera count is a second opinion. Both are checked against a hand count on the same walks. First goal: steps per minute within ±5% of the hand count.

Walking speed does not come from the steps: it is how fast the position changes. Steps give the rhythm (steps per minute) and the stops. Together, speed and steps give the step length (see Later). The offline prototype in [`walk_analysis.cadence`](../walk_analysis_with_camera/src/walk_analysis/cadence.py) counts steps in saved videos from the ankles lifting; `gait_monitor` counts when the feet are furthest apart ([`walk_analysis.streaming`](../walk_analysis_with_camera/src/walk_analysis/streaming.py)).

## Flagged moments and feedback

| What happens | How it is noticed | Spoken feedback to the patient |
| --- | --- | --- |
| Stops during a walk for more than N seconds | No movement and no steps | "Take your time, start again when ready" |
| Steps slower than the target | Steps per minute over the last few seconds | "Try to keep your pace" |
| Steps uneven | Big differences between the times of one step and the next | None |
| Walks much slower than at the start of the session | LiDAR speed, compared with the first walks | None |
| Person lost, or two people on the path | LiDAR | None; the walk is marked as not measured |

Other spoken feedback: "Ready when you are" when the person is on the path and has not started yet, and the walk count after each walk.

Each flagged moment gives the physiotherapist:

- a clip, from a few seconds before to a few seconds after the moment;
- the numbers that triggered it, for example the steps per minute before and during the moment;
- a short note made from a template, for example: "Walk 3, 01:42: stopped for 6 s. Steps per minute before the stop: 96, target 100."

N, the target and the other limits come from a session parameter file set by the physiotherapist. Their starting values are set from recordings, not chosen in advance.

## Ownership

The work was split by sensor so that both team members could work independently; since 2026-12-03 Leonid also builds the camera's step count. The `gait_interfaces` messages and the topics above are the contract between the parts; change them only together. The split of the clips is still to be agreed.

| Part | Owner | Packages |
| --- | --- | --- |
| LiDAR, camera step count, driving, session logic and dashboard | Leonid Pomortsev | `lidar_person_tracker`, `gait_monitor`, `walker_follower`, `drive_guard`, `drive_to_spot`, `walk_simulation`, `walk_session`, `session_reporter`, dashboard stack |
| Camera on the robot and audio | Matin Mahmoudzadeh | camera mount, `usb_cam` setup, `audio_cues` |
| To agree | | `clip_recorder` |

## Safety

- The robot drives only beside the walking path, never in the walking line, and keeps its distance to the person.
- The TurtleBot3 speed limits are not raised without a separate decision. Nav2 avoids obstacles on the way to the spot, and its commands go through `drive_guard` too. It and the follower never drive at the same time: `go_to_spot` does not start while the session's follower runs.
- The robot starts to follow only after the walker has stood still beside it for 2 s, so it does not drive towards someone walking up to it. It stops when it loses the person (`walker_follower`), or when anything is nearer than a safety distance in the direction it drives (`drive_guard`; 0.35 m to start with, set in tests). While driving, the tracker cannot tell a second person right next to the walker apart ([ADR 5](decisions/0005-follow-the-walker-with-the-odometry.md)); the safety distance has to cover that. Neither looks to the side: a person who steps into the robot from the side is not stopped for (seen in the simulation on 2026-12-01).
- The TurtleBot3 driver keeps the last speed command when commands stop arriving: it has no timeout. Checked in its code and on the real robot on 2026-11-27, when a stop sent from the laptop got lost over Wi-Fi and the robot drove on. So `drive_guard` runs on the robot and stops it when the commands or the scans stop for 0.5 s, before anything nearer than 0.35 m in the direction it drives, and when the scan does not show that direction ([ADR 6](decisions/0006-a-guard-on-the-robot-stops-it.md)). Every speed command goes through it, teleop included; `demo.sh` starts nothing while it finds anything else sending to `/cmd_vel` on the laptop or on the robot.
- One person, the walker, runs and tests the robot alone, as at home ([ADR 8](decisions/0008-one-person-runs-it-alone.md)). The robot stops when they stop walking or walk away; they can also stop it from the laptop they carry (it drives only while the laptop's session runs: Ctrl+C stops it at once, the laptop's Wi-Fi off within 3 s), or lift it. If the guard dies without its own stop, its launch file starts it again, and the new guard stops the robot.
- The robot gives no physical support and is not a clinical device.
- Video stays on the laptop, on the local network. Messages carry an anonymised ID, never a name.

## Later

- The session drives to the spot and back by itself, as its first and last step.
- Heart rate from a chest strap, as one more reason to flag a moment.
- Noticing a scream (microphone) or a fall (LiDAR).
- A beat to walk to.
- Step length (walking speed ÷ steps per second).
- Session start and stop button on an ESP32, over MQTT.
