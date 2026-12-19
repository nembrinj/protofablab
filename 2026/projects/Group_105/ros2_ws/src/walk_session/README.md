# walk_session

Follows a walking session from what the LiDAR tracker says about the walker: when a walk starts and ends, when the walker stops, and the numbers of each walk. When the walker stops, it sends a sentence to speak.

With `with_camera:=true`, it also adds up the steps the camera counted during each walk ([how](../../README.md#how-the-cameras-count-becomes-part-of-a-walk)). The walks, the stops and the cues always come from the LiDAR.

| | Name | Type |
| --- | --- | --- |
| Reads | `/person/state` | `gait_interfaces/PersonState` |
| Reads, with the camera | `/gait/steps`, `/gait/state` | `gait_interfaces/StepEvent`, `gait_interfaces/GaitState` |
| Publishes | `/session/walk_summary` | `gait_interfaces/WalkSummary`, when a walk ends |
| Publishes | `/session/cue` | `std_msgs/String`, the text to speak |
| Publishes | `/walk_session/panel` | `rviz_2d_overlay_msgs/OverlayText`, the session's panel for RViz |
| Publishes | `/session/running` | `std_msgs/Bool`: true 5 times a second while the node runs, false when it stops; [`walker_follower`](../walker_follower/README.md) drives only while it hears true |

- `walk_session/session.py`: the logic, without ROS.
- `walk_session/camera.py`: the camera's steps and coverage of one walk, without ROS.
- `walk_session/session_node.py`: the ROS 2 node around them.
- `walk_session/view.py`: the panel's text, without ROS.
- `walk_session/cue_speaker.py`: speaks `/session/cue` through the laptop's speaker.
- `config/params.yaml`: all parameters, with their meaning.
- `launch/session.launch.py`: the whole laptop side of a session: `lidar_person_tracker`, this node, `cue_speaker` and `session_reporter`; RViz with `rviz:=true`, in one of two [views](#in-rviz); [`walker_follower`](../walker_follower/README.md) with `follow:=true`; `gait_monitor` with `with_camera:=true`. With `on_robot:=true`, the tracker and the follower run on the robot instead, and neither starts here; `redraw:=true` as well starts them here only to draw, for a replay of a recording without their drawings ([robot README](../../robot/README.md#replay)).
- `rviz/full.rviz`, `rviz/demo.rviz`: RViz's two views. `walk_session/rviz_views.py` picks one, and turns the camera on in the full view.

## Walks and stops

A walk is one way along the path. With the robot parked, the LiDAR only sees the part of the path in front of it, about 5 m, so a walk is the part of one way that it saw.

| What | How it is noticed (default settings) |
| --- | --- |
| Walk starts | One person moves faster than 0.3 m/s the same way for 1 s |
| Walk ends | The person moves the other way for 1 s: the walk ends where they turned. Or the person is not seen for 2 s: they left the zone. Or Ctrl+C: the walk ends where they got furthest; standing there is not a stop. |
| Stop | During a walk: slower than 0.15 m/s, and no new step, for 3 s. Spoken once: "Take your time, start again when ready". |
| Not measured | Two people were seen during the walk, or the walker was lost nearer than 1.8 m to the middle of the zone, not at its edge. While the robot drives beside them, always when they are lost: so end the last walk by turning round, or with Ctrl+C while the robot still sees you |

While the robot drives beside the walker (`following` in `PersonState`), the walker walks at the robot's speed or slower, at most 0.21 m/s. Then a walk starts above 0.1 m/s, and a stop is slower than 0.08 m/s (`following_walk_speed_mps`, `following_stop_speed_mps`); the rest is the same. How these were chosen: [How we know it works](#how-we-know-it-works).

The numbers of a walk:

- duration: from start to end, stops included;
- steps: the difference in the tracker's step count;
- steps per minute and speed: over the time the walker moved (faster than the stop speed), so stops, short pauses and turning on the spot do not lower them;
- distance, for the speed: with the robot parked, from where the walker is along the path. While the robot drives beside them (`following` in `PersonState`), that hardly changes, so their speed over the floor is added up instead;
- stops.

The session ID is the time the node started, on the laptop's clock. The times inside the session come from the scans, so a recording can be replayed. At Ctrl+C it sends the walk in progress too, unless the walker has not got any further than where it started.

## Run

On the laptop, in a terminal of the desktop (the speech needs the desktop's sound), with `turtlebot3_bringup` running on the robot and the [dashboard](../../../dashboard/README.md) running:

```bash
ros2 launch walk_session session.launch.py broker_host:=<IP of the computer with the dashboard>
```

`broker_host` defaults to `localhost`. When the path is not in front of the robot, add its direction for the tracker, `facing_angle_rad:=<radians>` ([tracker README](../lidar_person_tracker/README.md#run)). To drive the robot beside the walker, the tracker and the follower run on the robot, and the session gets `on_robot:=true` ([`walker_follower`](../walker_follower/README.md#run)); `follow:=true` runs them here instead, for a replay or the simulation. To leave the cues unspoken, add `speak_on_laptop:=false`. `cue_speaker` uses `spd-say` from Ubuntu Desktop; set `speech_command` to use another program.

To try it without the robot, start the launch command, then replay a recording in a second terminal: `ros2 bag play <recording> --topics /scan`. A demo's recording plays again with one command, as the demo ran: `demo.sh --replay` ([robot README](../../robot/README.md#replay)). The tracker learns the empty room from the first 2 s of the recording. If it was recorded with the path beside or behind the robot, add that direction to the launch command, for example `facing_angle_rad:=3.14159` for behind.

### In RViz

Add `rviz:=true` to the launch command to watch the session. RViz shows it from above, in the `walking_path` frame of the [tracker](../lidar_person_tracker/README.md#in-rviz): the path lies across the screen, the robot in the middle above it. The panels need `rviz_2d_overlay_plugins` (`rosdep install` installs it).

- The robot's axes (red ahead, green to its left) and the LiDAR's points, in grey.
- From the tracker: the watched strip, the walker's points, and its status panel in the top right corner.
- From this node, a panel in the top left corner: the walk in progress, walking or stopped, with its steps and stops so far. Between walks, how many are done.
- From the [follower](../walker_follower/README.md#where-to-stand-in-rviz), while the robot waits to drive: where the walker stands to start it, a box on the path (yellow, green once ready), and a panel at the top in the middle ("Stand here", "Ready: walk").
- **Camera**: the camera's frames in a panel on the right, with `with_camera:=true` or a recording with the camera. Each viewer gets its own copy of the frames over the Wi-Fi.

Two views: `view:=full`, the default, to run a session, and `view:=demo`, for an audience (`demo.sh --view demo`).

| | `full` | `demo` |
| --- | --- | --- |
| Scan, the walker's points and the watched strip, the robot's axes, the session's and the tracker's panels | Yes | Yes |
| Camera | Off until ticked; on with `rviz_camera:=true` (`demo.sh --replay` sets it) | On, large, beside the map |
| The start box and its panel, the grid, the Displays list | Yes | No |

Where the camera's panel docks is in the files' `QMainWindow State`, made with Qt's `saveState`: RViz on its own docks it on the left, over the Displays list. To change a view, arrange it in RViz and save it over the file with File > Save Config As; RViz then drops the files' comments.

A walk that has ended can have a step or two fewer than the panel showed while it was in progress: a walk ends where the walker turned, so the steps after the turn go to the next walk.

## Tests

`colcon test --packages-select walk_session` runs the tests and the lint. The tests use made-up tracker messages.

Without ROS, from this folder: `PYTHONPATH=. python3 -m pytest test/test_session.py test/test_camera.py test/test_view.py test/test_rviz_views.py` (needs `pytest` and `PyYAML`).

## How we know it works

Replays of lab recordings through the whole launch file, with the dashboard: walks and stops as the walker did them; a demo's recording replayed with `demo.sh --replay` gives the demo's walks, to the step; 86–96 steps per minute at 0.63–0.80 m/s, and 49–78 in a slow walk; a walk with a second person not measured. A walk still in progress when a replay ends is sent and reaches the broker. In the final demo on the robot, the steps beside the robot, 9 and 8, were the same as a count by hand (the last one is unsure: a wheel broke); that is all that was compared with one so far (manual test step 9 does it for more walks).

A walk can start too early: in the final demo, the walker walked fast into the start box, so the first walk began there, with 4 steps more (13 in all), and the wait in the box counted as a stop and was answered with the cue.

Beside the driving robot, from a driving recording: the distance added up from the walker's speed ended 0.11 m from the odometry's, and was at most 0.31 m off on the way, because the speed is fitted over 1 s. The walk and stop speeds there come from the tracker's messages of the lab following runs and of the `follow` [simulation](../walk_simulation/README.md): while the robot still drives to catch up, a standing walker seems to move at up to 0.17 m/s for single scans; once it stands, within 0.03 m/s. With 0.1 and 0.08 m/s, all 8 walks of a following run were found, each stop 3–4 s after the walker stood still; with the parked speeds, its first three walks were one. A walker much slower than 0.1 m/s is not walking for the session, and one at about 0.12 m/s is noticed late now and then: in the lab, walk at about 0.15 m/s.

## Manual test on the real robot

Setup: as in the [tracker's manual test](../lidar_person_tracker/README.md#manual-test-on-the-real-robot), with the launch command above instead of the tracker's, and the dashboard open in a browser.

1. Start with the path clear. Expected: "Session ... started", "Empty room learned", "Connected to the MQTT broker".
2. Walk through the whole zone and out of it at a normal pace. Expected: "Walk 1 started" about 1.5 s after you start walking, "Walk 1 ended: measured" about 2 s after you leave the zone, "Walk 1 sent to the dashboard", and within 10 s a new row in the dashboard's Sessions table (reload the page to pick the new session in the Session menu).
3. Walk into the zone, turn around in the middle, and walk back out. Expected: two walks; the first one ends where you turned.
4. Walk, stand still in the middle for 5 s, then walk on. Expected: about 3 s after you stop, "the walker stopped", and the laptop says "Take your time, start again when ready". The walk has 1 stop, and its steps per minute are close to those of a walk without a stop.
5. Walk, pause for 2 s, walk on. Expected: no stop.
6. Walk through the zone carrying a chair, put it down in the middle of the path, and walk on: from then on, the LiDAR sees two people ([ADR 8](../../../docs/decisions/0008-one-person-runs-it-alone.md)). Expected: the walk is not measured. Take the chair away.
7. Stop the broker (`docker compose stop mosquitto` in `dashboard/`), do a walk, then start it again. Expected: "No MQTT broker" warnings with 1 walk waiting, then "Walk ... sent to the dashboard" once the broker is back.
8. Walk, stand still for 5 s, then press Ctrl+C. Expected: "Walk 1 ended: measured" with 0 stops, and the walk on the dashboard.
9. Film a few walks with a phone on a stand, and count the steps and take the time in the videos. Compare those steps per minute with the walk's.
10. Start with `rviz:=true` and do steps 2 and 4 again. Expected: the path across the screen below the robot, the walker's points green and moving the same way as you, the position in the tracker's panel going up as you walk to the robot's left, the steps going up as you walk, and the left panel showing "Walk 1: walking", then "stopped", then "1 walk done". With a chair on the path as well: orange points. Then switch the tracker to driving mode and drive the robot beside you: the robot stays in the middle, and the tracker's panel says "Following".
11. Walks beside the driving robot: start with `follow:=true` instead, set up as for the [follower's manual test](../walker_follower/README.md#manual-test-on-the-real-robot), the laptop in your hands. Stand beside the robot until the follower says `Ready: walk when you like`, then walk 2 m at about 0.15 m/s (1 m in 7 s), stand still 6 s, walk on, turn and walk back, stand still 6 s, then Ctrl+C. Expected: "Walk 1 started" within about 2 s of walking; about 3 s after each time you stand still, "the walker stopped" and the spoken cue; at the turn "Walk 1 ended: measured", with 1 stop and about 0.15 m/s; at Ctrl+C "Walk 2 ended: measured", with 0 stops; both walks on the dashboard. Standing still while the robot still drives to catch up with you can be noticed late, or not at all.
