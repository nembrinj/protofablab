# Architecture

How the system is built: what runs where, what the parts send each other, and how each number is measured. For the project as a whole, see the [report](../report.md); for why it is built this way, the [design decisions](decisions/).

- [Overview](#overview)
- [Physical setup](#physical-setup)
- [Session flow](#session-flow)
- [Components](#components)
- [ROS 2 interfaces](#ros-2-interfaces)
- [MQTT interface](#mqtt-interface)
- [Measurements](#measurements)
- [Safety](#safety)
- [Who built what](#who-built-what)

## Overview

The robot drives beside a person who walks back and forth, a little ahead of them, with a camera on their legs. It measures each walk with its LiDAR and the camera, the laptop speaks when the walker stops, and each walk goes to the physiotherapist's dashboard. In this document, a *walk* is one way along the path, from one turn to the next.

![System architecture](img/architecture.svg)

| For | What | When |
| --- | --- | --- |
| Walker | A spoken sentence when they stop | During the walk |
| Physiotherapist | The numbers of each walk, and the trend over the sessions | Seconds after each walk |
| Whoever runs the session | The scan, the walker, where to stand and the video, in RViz | Live |

Everything that moves the wheels runs on the robot, so driving does not wait for the Wi-Fi. Everything that only watches runs on the laptop ([ADR 2](decisions/0002-what-runs-on-robot-and-laptop.md)).

## Physical setup

![Walking path setup](img/setup.svg)

- A straight, flat, free path, with room beside it for the robot.
- The robot stands parallel to the path, 1–2 m from it. The LiDAR watches 0.5–3.5 m to that side and 2.5 m to either side of the robot along the path.
- The camera is on a 3D-printed mount, low on the robot, and points straight to the side. It sees the walker from the hips down.
- The robot drives forward on one walk and backward on the walk back, so the camera stays on the walker's side and the robot never turns round ([ADR 1](decisions/0001-robot-drives-beside-the-walker.md)).

The robot can also stay parked: the LiDAR then measures the 5 m of the path in front of it.

## Session flow

1. **Start.** One command on the laptop, `demo.sh`, starts the robot's part and the laptop's ([ADR 10](decisions/0010-one-command-starts-the-demo.md)). The robot is placed beside the path by hand. In the simulation, it drives there by itself with Nav2 ([ADR 7](decisions/0007-drive-to-the-spot-with-nav2.md)).
2. **Learn the room.** The tracker remembers the scan of the empty room, for about 2 seconds. The path must be clear.
3. **Ready.** The walker stands still beside the robot for 2 seconds. RViz shows where: a yellow box that turns green.
4. **Walks.** The walker walks, and the robot drives beside them. The session notices where each walk starts and ends and when the walker stops, has the stop cue spoken, and sends each walk to the dashboard as it ends.
5. **End.** Ctrl+C stops the robot and sends the walk in progress. The recording is copied from the robot to the laptop.

## Components

### Robot (TurtleBot3 Burger, Raspberry Pi)

| Component | Package | Role |
| --- | --- | --- |
| Robot drivers | `turtlebot3_bringup` (existing) | LiDAR, wheels, odometry. Starts when the robot is switched on |
| Drive guard | [`drive_guard`](../ros2_ws/src/drive_guard/README.md) | The only sender to the wheels. Passes the speed commands on, and stops the robot when they or the scans stop, or before something in the way ([ADR 6](decisions/0006-a-guard-on-the-robot-stops-it.md)). Starts when the robot is switched on |
| LiDAR person tracker | [`lidar_person_tracker`](../ros2_ws/src/lidar_person_tracker/README.md) | Position, speed and steps of the walker. With the robot parked, it compares each scan with the empty room ([ADR 4](decisions/0004-find-the-walker-against-the-empty-room.md)); while the robot drives, it follows the walker's points with the odometry ([ADR 5](decisions/0005-follow-the-walker-with-the-odometry.md)) |
| Walker follower | [`walker_follower`](../ros2_ws/src/walker_follower/README.md) | Drives at the walker's speed, 0.3 m ahead of them, and holds the robot's heading along the path ([ADR 9](decisions/0009-the-follower-holds-the-heading.md)) |
| Camera driver | `usb_cam` (existing) | 640 × 480 JPEG frames, 10 per second, about 0.25 MB/s over the Wi-Fi |
| Recording | `ros2 bag record` (existing) | The sensors, the video and what the nodes said, to replay a session later |

### Laptop (Ubuntu 24.04, ROS 2 Jazzy)

| Component | Package | Role |
| --- | --- | --- |
| Gait monitor | [`gait_monitor`](../ros2_ws/src/gait_monitor/README.md) | Finds the legs in the camera's frames with YOLO11n Pose ([ADR 11](decisions/0011-the-camera-finds-the-legs-with-yolo.md)) and counts the steps |
| Session | [`walk_session`](../ros2_ws/src/walk_session/README.md) | Walks, stops and the numbers of each walk; compares the camera's steps with the LiDAR's; tells the follower that the session runs |
| Cue speaker | `cue_speaker` in `walk_session` | Speaks the cues through the laptop's speaker |
| Session reporter | [`session_reporter`](../ros2_ws/src/session_reporter/README.md) | Sends each walk over MQTT; keeps the walks while the broker cannot be reached |
| Live view | RViz (existing) | Two views, set up in `walk_session`: one to run a session, one for an audience |
| Dashboard | [`dashboard/`](../dashboard/README.md), in Docker Compose | Mosquitto, Telegraf, InfluxDB and Grafana ([ADR 3](decisions/0003-mqtt-and-grafana-dashboard.md)). Can run on another computer |
| Navigation | [`drive_to_spot`](../ros2_ws/src/drive_to_spot/README.md) | A map of the room with Cartographer, and driving to a named spot with Nav2. Shown in the simulation only |

The messages our nodes send each other are in `gait_interfaces`. The logic of each node is in modules without ROS, so it can be tested without a robot.

### Simulation (development only)

[`walk_simulation`](../ros2_ws/src/walk_simulation/README.md) takes the place of the robot: the TurtleBot3 in Gazebo with the lab robot's LiDAR, `drive_guard`, and a walker who follows a scenario. The laptop's nodes run unchanged. It only runs on `ROS_DOMAIN_ID` 77, so it cannot drive the real robot.

## ROS 2 interfaces

| Topic, service or action | Type | From → to | Content |
| --- | --- | --- | --- |
| `/scan` | `sensor_msgs/LaserScan` | `turtlebot3_bringup` → `lidar_person_tracker`, `drive_guard`, Nav2 | LiDAR distances, about 9 times a second |
| `/odom` | `nav_msgs/Odometry` | `turtlebot3_bringup` → `lidar_person_tracker`, `walker_follower`, Nav2 | Where the robot is, from its wheel turns |
| `/person/state` | `gait_interfaces/PersonState` | `lidar_person_tracker` → `walk_session`, `walker_follower` | Number of people, the walker's position along the path and speed over the floor, steps, and whether the walker is being followed |
| `/lidar_person_tracker/relearn_background` | `std_srvs/srv/Trigger` | by hand → `lidar_person_tracker` | Learn the empty room again |
| `/drive_guard/cmd_vel` | `geometry_msgs/TwistStamped` | `walker_follower`, teleop or Nav2 → `drive_guard` | Speed commands for the robot, one sender at a time |
| `/cmd_vel` | `geometry_msgs/TwistStamped` | `drive_guard` → `turtlebot3_bringup` | The same commands, guarded |
| `/camera/image_raw/compressed` | `sensor_msgs/CompressedImage` | `usb_cam` → `gait_monitor`, RViz | JPEG frames with the camera's time |
| `/gait/steps` | `gait_interfaces/StepEvent` | `gait_monitor` → `walk_session` | One message per step: when the foot landed, and how fast it moved |
| `/gait/state` | `gait_interfaces/GaitState` | `gait_monitor` → `walk_session` | For each frame: whether the legs were seen, steps so far, model |
| `/gait/health` | `std_msgs/String` | `gait_monitor` → for diagnosis | `ok`, `no_pose`, `legs_unavailable`, `stale_timestamp`, `camera_timeout` or `error` |
| `/session/running` | `std_msgs/Bool` | `walk_session` → `walker_follower` | True 5 times a second while the session runs; the robot drives only while it hears it |
| `/session/cue` | `std_msgs/String` | `walk_session` → `cue_speaker` | The sentence to speak |
| `/session/walk_summary` | `gait_interfaces/WalkSummary` | `walk_session` → `session_reporter` | The numbers of one walk |
| `navigate_to_pose` | `nav2_msgs/action/NavigateToPose` | `go_to_spot` → Nav2 | The spot beside the path |

For RViz only, sent while it listens:

| Topic | Type | Content |
| --- | --- | --- |
| `/lidar_person_tracker/markers` | `visualization_msgs/MarkerArray` | The watched strip and the walker's points |
| `/walker_follower/markers` | `visualization_msgs/MarkerArray` | The box the walker stands in to start the robot |
| `/lidar_person_tracker/panel`, `/walk_session/panel`, `/walker_follower/panel` | `rviz_2d_overlay_msgs/OverlayText` | What the tracker sees, the walk in progress, and what to do |
| `/tf_static`: `base_scan` → `walking_path` | `tf2_msgs/TFMessage` | The LiDAR's frame, turned along the path |

In the simulation, `/simulation/walker`, `/simulation/robot` and `/simulation/leg` say where the walker and the robot really are, for the report at the end of a run.

## MQTT interface

The broker is Mosquitto, on port 1883, on the local network only. `session_reporter` sends one JSON message per walk to `rehab/<patient_id>/walk`; `patient_id` is an anonymised ID, never a name.

| Field | Meaning |
| --- | --- |
| `session_id`, `walk` | The session, by its start time, and the number of the walk in it |
| `measured` | `false` when two people were seen, or the walker was lost on the way |
| `duration_s` | From the start of the walk to its end, stops included |
| `steps`, `cadence_spm`, `speed_mps`, `stops` | From the LiDAR. Steps per minute and speed leave the stops out |
| `camera_valid`, `camera_coverage` | Whether the camera's count is used, and the part of the walk in which it saw the legs |
| `camera_steps`, `camera_cadence_spm` | Only when `camera_valid`: the steps from the start of the walk to its end, and per minute of the LiDAR's walking time, times the coverage |
| `camera_model`, `camera_algorithm` | What counted the camera's steps |

A number that is not known is left out of the message, not sent as zero. Each walk is stored at the time it reaches the broker, on the laptop's clock.

## Measurements

| Measurement | Sensor | How |
| --- | --- | --- |
| Position along the path | LiDAR, odometry | The middle of the walker's points. Parked: the points nearer than the empty room. Driving: the points within 0.6 m of where the walker should be that are not part of the room |
| Walking speed | LiDAR, odometry | The slope of a line through the positions of the last second, over the floor |
| Steps | LiDAR | One step each time the walker's points close up by at least 12 cm (one leg passes the other) and the walker has moved on by at least 15 cm since they were last apart |
| Steps, second count | Camera | One step each time a foot moves against the floor and stands again ([ADR 12](decisions/0012-the-camera-counts-steps-by-foot-motion.md)) |
| Stop | LiDAR | During a walk, slower than 0.08 m/s (0.15 m/s with the robot parked) and no new step for 3 s |

The LiDAR's count is the main one, because the LiDAR sees the whole walk. The camera counts only while the legs are in its picture, and its count is used when that was at least half of the walk. The two counts do not depend on each other: the LiDAR only says when a walk starts and ends, and how long the walker walked, for the camera's steps per minute.

Speed and steps are independent: the speed is how fast the position changes, not the number of steps. How well each number was checked, and where it fails, is in the package READMEs and in the [results](../report.md#discussion-of-achieved-results).

## Safety

| Rule | How |
| --- | --- |
| The robot stays beside the path | It drives straight along it, forward and backward, and holds its heading |
| It does not drive towards someone walking up to it | It starts only after the walker stood still beside it for 2 s |
| It stops when it loses the walker | `walker_follower`: not seen for 0.5 s |
| It stops when the laptop or the Wi-Fi is gone | `walker_follower` drives only while it hears the session: 3 s without it, and the robot stops |
| It stops when the commands stop | The TurtleBot3 driver keeps the last command for ever, so `drive_guard` stops the robot 0.5 s after the last one |
| It stops before obstacles | `drive_guard`: anything nearer than 0.35 m in the direction it drives, or no view in that direction |
| It stays slow | `walker_follower` drives at most 0.2 m/s, and `drive_guard` passes on at most 0.22 m/s |
| Nothing drives it past the guard | `demo.sh` refuses to start while anything else sends to `/cmd_vel` |

Not covered:

- The guard looks ahead and behind, not to the side: the robot does not stop for a person who steps into it from the side.
- It sees only what is at the height of the LiDAR: no low step and no table top.
- While the robot drives, the tracker cannot tell a second person right next to the walker apart.
- If `drive_guard` crashes, it takes 2.1 s to start again, and the robot drives on for about 0.4 m.

One person, the walker, runs the robot alone, as at home: they can stop it by standing still, by walking away, from the laptop, or by lifting it ([ADR 8](decisions/0008-one-person-runs-it-alone.md)). The robot gives no physical support and is not a medical device.

The video stays on the robot and the laptop, on the local network. The dashboard gets an anonymised ID, never a name.

## Who built what

The `gait_interfaces` messages and the topics above are the contract between the parts.

| Part | Built by |
| --- | --- |
| `lidar_person_tracker`, `walker_follower`, `drive_guard`, `walk_session`, `session_reporter`, `drive_to_spot`, `walk_simulation`, the one-command demo, the dashboard | Leonid Pomortsev |
| The 3D-printed camera mount, the camera on the robot, the video prototype in [`walk_analysis_with_camera/`](../walk_analysis_with_camera/README.md) with its pose models, the first versions of `gait_monitor`, of the camera's comparison with the LiDAR in `walk_session`, and of the camera's part of the dashboard; both rules by which the camera counts steps | Matin Mahmoudzadeh |
| `gait_monitor` since December, without the step rules | Leonid Pomortsev |
