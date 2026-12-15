# walker_follower

Drives the robot beside the walker, a little ahead of them, from what the LiDAR tracker says ([ADR 1](../../../docs/decisions/0001-robot-drives-beside-the-walker.md)). It runs on the robot, together with the tracker, and sends its commands to [`drive_guard`](../drive_guard/README.md) there, which stops the robot when they stop arriving. So the scans, the odometry and the commands do not wait for the Wi-Fi ([ADR 2](../../../docs/decisions/0002-what-runs-on-robot-and-laptop.md)). It drives only while the session runs on the laptop. For replays and the simulation, everything runs on one computer.

| | Name | Type |
| --- | --- | --- |
| Reads | `/person/state` | `gait_interfaces/PersonState` |
| Reads | `/odom` | `nav_msgs/Odometry`, for the heading |
| Reads | `/session/running` | `std_msgs/Bool`, from [`walk_session`](../walk_session/README.md) |
| Publishes | `/drive_guard/cmd_vel` | `geometry_msgs/TwistStamped` |
| Publishes | `/walker_follower/markers` | `visualization_msgs/MarkerArray`, where to stand, for RViz |
| Publishes | `/walker_follower/panel` | `rviz_2d_overlay_msgs/OverlayText`, what to do, for RViz |

- `walker_follower/follower.py`: the logic, without ROS.
- `walker_follower/session_watch.py`: whether the session runs, and when the node ends itself, without ROS.
- `walker_follower/view.py`: what it shows in RViz, without ROS.
- `walker_follower/follower_node.py`: the ROS 2 node around them.
- `config/params.yaml`: all parameters, with their meaning.
- `launch/follow.launch.py`: the tracker in driving mode and this node, on the robot.

## How it drives

The walking path runs along the robot's side, and the robot drives straight along it, forward or backward, holding its heading (below). Its speed along the path:

> the walker's speed + 0.5 /s × (how far the walker is from where they should be)

The walker should be 0.3 m behind the robot, in the direction they walk. The first part keeps the robot at the walker's speed without falling behind; the second closes the gap when it grows or shrinks.

| What the walker does (default settings) | What the robot does |
| --- | --- |
| Found by the tracker, walks up to the robot, or stands more than 1 m from its middle along the path | Stands still |
| Has stood still beside it, within 1 m of its middle along the path, for 2 s | Stands still, ready |
| Then walks faster than 0.1 m/s | Drives along, until it is 0.3 m ahead of them, then at their speed |
| Stops | Slows down and stops 0.3 m ahead of them |
| Turns round at the end of the path | Drives back past them, beside the path, to be 0.3 m ahead on the walk back |
| Walks faster than 0.2 m/s | Drives at 0.2 m/s and falls behind |
| Not seen for less than 0.5 s | Keeps its speed |
| Not seen for 0.5 s | Stops |
| Lost by the tracker, or the tracker is not following anybody | Stops at once; once found again, waits for them to stand beside it |
| No message from the tracker for 0.5 s | Stops |
| The session stops, or is not heard for 3 s (the laptop gone, or its Wi-Fi off) | Stops at once; once the session runs again, waits for them to stand beside it |
| No session for a minute, counted from the start too | The follower ends, and the tracker with it (below) |
| The robot turns away from the path's direction while it follows, by itself or knocked | Turns back, at most 0.1 rad/s |

Standing beside the robot first means it does not drive towards a walker who comes up to it along the path, and starts from where the walker wants to start. Replayed through lab recordings where the walker came up along the path, it stood still while they came in, and was ready once they had stood beside it; in the four [simulation](../walk_simulation/README.md) scenarios it was ready 2.5 s after the tracker found the walker. The walker gives the start by standing, so no command from the laptop is needed ([ADR 8](../../../docs/decisions/0008-one-person-runs-it-alone.md)).

### Where to stand, in RViz

The session's RViz view (`rviz:=true`) shows where to stand: a box on the path, across the strip the tracker watches and 1 m to either side of the robot's middle, and a panel at the top of the view, in the middle.

| Follower | In RViz | Panel |
| --- | --- | --- |
| Waiting for the walker to stand still beside it | Yellow box | Stand here |
| Ready | Green box | Ready: walk |
| Driving, or waiting for anything else (the tracker to find the walker, the session) | No box | No panel |

Before, only the robot's log said `Ready`, and the zone was 0.6 m to either side: on the real robot, walkers stood still 1.2–2.6 m from its middle, and it never started. Replayed with 1 m, those runs still would not have started: the box is what tells the walker where to stand. A wider zone starts the robot further from the walker, and it drives no faster than 0.2 m/s to get 0.3 m ahead of them.

The speed changes by at most 0.4 m/s per second; a stop is immediate. The follower needs the tracker in driving mode: it drives only while `PersonState.following` is true, and the tracker can only find the walker while the robot stands where it learned the empty room ([ADR 5](../../../docs/decisions/0005-follow-the-walker-with-the-odometry.md)). Once the walker is lost after the robot has driven, the tracker looks for them on their line ([tracker README](../lidar_person_tracker/README.md#modes)); once it has found them, the robot waits for them to stand beside it again.

### Holding the heading

On the robot, it turned by itself while it drove: about 4° per metre, towards the walker's line. So while it follows, the follower turns it back to the heading it had in the odometry while it stood where it found the walker, which is the path's direction for the tracker ([ADR 9](../../../docs/decisions/0009-the-follower-holds-the-heading.md)):

> turn = 1 /s × (how far it is turned from that heading), at most 0.1 rad/s; none within 1°

| Situation | Turn |
| --- | --- |
| Following, the odometry arriving | Back to the heading |
| Before it drives, stopped because the walker is not seen, walker lost | None |
| No odometry for 0.5 s | None; the log says `No odometry: not holding the heading` |
| `hold_heading:=false` in the launch command | None |

Within 1° it sends no turn, so the robot does not get a tiny turn on every scan, and `drive_guard` sees a plain stop. With a drift of 4° per metre, it stays turned by about that 1°: in the tests, 8 cm off its line after 4.8 m, against 20° and 0.83 m without holding the heading. What it has already moved sideways stays. In the [simulation](../walk_simulation/README.md), where the robot keeps its line, a short turn sent straight to `/cmd_vel` in the middle of the `demo` walk knocked it by 14°: it was back to 3° after 3 s and within 1° after 5 s, 8 cm nearer the path. With `hold_heading:=false`, the same knock left it turned by 18°, 0.78 m nearer the path 20 s later. The `follow`, `in_the_way` and `leaves` scenarios ran as before.

The robot drives at most 0.22 m/s (0.21 m/s measured), so getting ahead again after a turn is slow: it has to cover twice the lead, 0.6 m, at the difference between its speed and the walker's. Behind or beside the walker, the camera still sees the legs, from another angle.

Limits of this first version:

- It does not keep the side distance to the path: it holds its heading, but does not come back to its line, so it must be placed parallel to the path.
- It does not know where the path ends.
- It does not notice a walker who comes at the robot from the side, and `drive_guard` only looks ahead and behind: in the simulation they met.
- While driving, the tracker cannot tell a second person right next to the walker apart (ADR 5).

## Run

For a demo, one command on the laptop starts this on the robot and the session on the laptop: [`demo.sh`](../../robot/README.md). By hand, on the robot, with `turtlebot3_bringup` and [`drive_guard`](../drive_guard/README.md) running there, and the path on the robot's left (`-1.5708` on its right):

```bash
ros2 launch walker_follower follow.launch.py facing_angle_rad:=1.5708
```

It starts the tracker in driving mode and this node. `hold_heading:=false` keeps it from turning the robot. The node refuses to start when the path is not at the robot's side (`facing_angle_rad` more than 10° from ±1.5708). On the laptop, the session without either of them:

```bash
ros2 launch walk_session session.launch.py on_robot:=true rviz:=true broker_host:=<IP of the computer with the dashboard>
```

The robot drives only while the session runs. With everything on one computer (a replay, the simulation), `follow:=true` instead of `on_robot:=true` starts both in the session: `ros2 launch walk_session session.launch.py follow:=true facing_angle_rad:=1.5708 rviz:=true`.

Start the session within a minute: after a minute without it, the follower ends (`Ending: no session for 60 s`). A demo that could not reach the robot at its end (the laptop or its Wi-Fi gone) left it running, and it would follow the walker in a later session on the same `ROS_DOMAIN_ID`. When the follower ends, for whatever reason (a minute without the session, a crash, a wrong setting at the start), the launch file ends the tracker with it; started by `demo.sh`, the camera and the recording end too, and with `follow:=true` the whole session.

`deploy.sh` copies these packages to the robot and builds them there ([robot README](../../robot/README.md)); `demo.sh` does it by itself when they changed. The robot also needs `sudo apt install ros-jazzy-rviz-2d-overlay-msgs` (the RViz panels of the tracker and this node), once, with internet.

The laptop sees the robot's topics over ROS 2. If it sees none of them although `ping` reaches the robot, the Wi-Fi does not pass the multicast messages by which ROS 2 finds the other computers (as on the lab network). `demo.sh` handles that itself; in other terminals of the laptop:

```bash
export ROS_STATIC_PEERS=<robot IP>
export FASTRTPS_DEFAULT_PROFILES_FILE=<ros2_ws>/fastdds_peers.xml
ros2 daemon stop    # once: the daemon keeps what it found before
```

Without the profile only the first four ROS programs on the robot are found: the guard was not, and the robot did not move while the follower sent commands.

The log says what it does: `Waiting for the session (/session/running) before driving`, `The session runs: following the walker`, `Waiting for the walker to stand beside the robot`, `Ready: walk when you like`, `Driving beside the walker`, `Stopped: walker not seen`, `Stopped: the tracker does not follow the walker`, `Stopped: no walker state for ... s`, `Stopped: the session no longer runs`, `No odometry: not holding the heading`, `Ending: no session for 60 s (/session/running)`.

To see it drive, without a robot, run it in the simulation: [`walk_simulation`](../walk_simulation/README.md). To see what it would send on a recording, replay a driving recording in a second terminal, on another `ROS_DOMAIN_ID` than the robot's: `ros2 bag play lab_driving_1 --topics /scan /odom`, and `ros2 topic echo /drive_guard/cmd_vel`.

## Tests

`colcon test --packages-select walker_follower` runs the tests and the lint. The tests drive a simple model of the robot beside a made-up walker: the robot drives and turns at the speeds it is asked for, at once, the tracker sees the walker exactly, and the robot can be made to turn by itself while it drives, 4° per metre as on the real robot. They check the logic, not how well it drives the real robot.

`test_session_watch.py` checks when the session counts as running, and that the follower ends a minute after it last ran, or after its start when no session comes. `test_view.py` checks what RViz shows in each state.

Without ROS, from this folder: `PYTHONPATH=. python3 -m pytest test/test_follower.py test/test_session_watch.py test/test_view.py` (needs `pytest`).

## How we know it works

The tests (above), replays of lab recordings through the tracker, this node and the guard (also with this node and the tracker started apart from the session, as on the robot: the same walks as live; Ctrl+C on the session stopped the robot at once, killing it stopped the robot after 3 s), the [simulation](../walk_simulation/README.md) scenarios, and runs on the robot. There it stopped 0.28–0.31 m ahead of a standing walker, drove backward with them within about 1 s of their turn, never lost them, and fell behind a walker faster than 0.2 m/s. With the heading held, it stayed within 3.3° of its heading over 6.45 m, checked with the scans of the room ([ADR 9](../../../docs/decisions/0009-the-follower-holds-the-heading.md)). That it ends after a minute without the session: `test_session_watch.py`, and `demo.sh --sim` with the laptop's side killed while the robot followed: the robot stopped 2.9 s later, and the follower ended 60 s after the session's last word, with the tracker, the recording and their services ([robot README](../../robot/README.md#tests)). Where to stand: in the `follow` simulation, the yellow box and `Stand here` came when the tracker followed the walker, green and `Ready: walk` when the log said `Ready: walk when you like`, and both went when the robot drove.

## Manual test on the real robot

Setup: the path on the robot's left, 1–2 m from it, straight and clear for at least 4 m in front of and behind the robot; the robot parallel to it. `turtlebot3_bringup`, `drive_guard` and `follow.launch.py` running on the robot, the session on the laptop (Run, above). Written for one person alone, the walker ([ADR 8](../../../docs/decisions/0008-one-person-runs-it-alone.md)): carry the laptop, with the session's terminal in front. To stop the robot: stop walking, press Ctrl+C, or lift it. Walk slowly, at about 0.1–0.15 m/s.

1. Start with the path clear. Expected: `Empty room learned`; the follower says `The tracker does not follow the walker`; the robot stands.
2. Walk up to the robot along the path, from about 2 m, and stand beside it, in the yellow box in RViz. Expected: `Following the walker` (tracker), `Waiting for the walker to stand beside the robot`, the yellow box and `Stand here`; the robot stands while you walk up; 2 s after you stand, `Ready: walk when you like`, the box green and `Ready: walk`.
3. Walk slowly along the path, towards the robot's front. Expected: within about a second `Driving beside the walker`, and the box and the panel gone; the robot gets about 0.3 m ahead of you and then stays there, at your speed.
4. Stop. Expected: the robot slows down and stops, about 0.3 m ahead of you.
5. Turn round and walk back. Expected: the robot drives backward, passes you beside the path, and is ahead of you again after a few seconds.
6. Step off the path and out of the LiDAR's view while it drives. Expected: the robot stops within about half a second; `Stopped: walker not seen`, then `Walker lost`.
7. Walk faster than 0.2 m/s. Expected: the robot drives at 0.2 m/s at most and falls behind.
8. While it drives, press Ctrl+C in the session's terminal on the laptop. Expected: the robot stops at once; `Stopped: the session no longer runs` on the robot. Start the session again within a minute: the robot waits for you to stand beside it.
9. While it drives, switch off the laptop's Wi-Fi. Expected: the robot stops within about 3 s (`Stopped: the session no longer runs`). Switch it on again within a minute: the robot waits for you to stand beside it.
10. Ctrl+C on the session, and wait a minute. Expected: `Ending: no session for 60 s (/session/running)` on the robot, then the tracker ends and `follow.launch.py` returns to the prompt.
11. The heading: before step 3, tape a line on the floor along the robot's side. After step 5, once it stands: expected parallel to the tape within about 5°, and not turning to and fro while it stands. Then steps 3–5 again with `hold_heading:=false`: how far it turned shows what the correction takes away (about 4° per metre without it).
12. Record `ros2 bag record /scan /odom /tf /tf_static /person/state /drive_guard/cmd_vel /cmd_vel` during steps 3–7, and film steps 3–5 from the side with a phone on a stand: the gap to the walker sets `lead_m` and `gap_gain_per_s`.
