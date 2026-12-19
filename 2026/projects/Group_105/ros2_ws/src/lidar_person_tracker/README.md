# lidar_person_tracker

Finds a walking person in the LiDAR scans and publishes where they are along the walking path, how fast they move, and how many steps they took. It works with the robot parked, and has a second mode for while it drives beside the walker; then it runs on the robot, with [`walker_follower`](../walker_follower/README.md#run). How it works and why: [ADR 4](../../../docs/decisions/0004-find-the-walker-against-the-empty-room.md) (parked) and [ADR 5](../../../docs/decisions/0005-follow-the-walker-with-the-odometry.md) (driving).

| | Name | Type |
| --- | --- | --- |
| Reads | `/scan` | `sensor_msgs/LaserScan` |
| Reads | `/odom` | `nav_msgs/Odometry` |
| Publishes | `/person/state` | `gait_interfaces/PersonState` |
| Publishes | `/lidar_person_tracker/markers` | `visualization_msgs/MarkerArray`, for RViz |
| Publishes | `/lidar_person_tracker/panel` | `rviz_2d_overlay_msgs/OverlayText`, the status panel for RViz |
| Publishes | `/tf_static`: the scan's frame → `walking_path` | `tf2_msgs/TFMessage`, for RViz |
| Service | `/lidar_person_tracker/relearn_background` | `std_srvs/srv/Trigger` |

The node publishes nothing on `/person/state` while it learns the empty room: for the first 15 scans (about 2 s) it remembers how far away the walls and furniture are in each direction. This is not a map of the room (no SLAM), only one remembered scan to compare with. Position and speed are `NaN` unless exactly one person is on the path. `following` is true while the tracker follows the walker in driving mode; [`walker_follower`](../walker_follower/README.md) drives the robot only then.

`steps` counts the walker's steps since the empty room was learned. Take the difference between two messages to get the steps in between. It does not go up while nobody or two people are on the path, and steps while turning on the spot are mostly not counted.

- `lidar_person_tracker/tracker.py`: the logic, without ROS.
- `lidar_person_tracker/steps.py`: the step count, without ROS.
- `lidar_person_tracker/odometry.py`: where the robot was when a scan was taken, without ROS.
- `lidar_person_tracker/view.py`: what the node draws in RViz, without ROS.
- `lidar_person_tracker/tracker_node.py`: the ROS 2 node around it.
- `config/params.yaml`: all parameters, with their meaning.

## Run

```bash
ros2 launch lidar_person_tracker tracker.launch.py
ros2 topic echo /person/state
```

The robot must face the walking path, and the path must be clear for the first 2 seconds. The node watches the floor from 0.5 m to 3.5 m in front of the robot, and 2.5 m to each side. If the path is not in front of the robot, give its direction with `facing_angle_rad:=<radians>` on the launch command, counter-clockwise from the robot's front: `1.5708` when the path is on its left, `-1.5708` on its right, `3.14159` behind it.

## Modes

The `mode` setting chooses how the walker is found. Set it at start-up with `mode:=driving` on the launch command, or change it while the node runs: `ros2 param set /lidar_person_tracker mode driving`. The other settings are read at start-up only; the node refuses to change them while it runs.

| Mode | Robot | How the walker is found |
| --- | --- | --- |
| `static` (default) | Parked | In every scan, against the empty room |
| `driving` | Parked until the walker is found, then driving | Found against the empty room, then followed: in each scan, only the points within 0.6 m of where the walker should be and not part of the empty room, placed in the odom frame with the odometry |

In driving mode, `position_m` is from the robot and `speed_mps` is over the floor, so the walker's speed does not change when the robot drives. When the walker is not seen for 1.5 s, they are lost: over the lab's Wi-Fi the scans sometimes stopped for 1.0–1.4 s.

The empty room is placed in the odom frame too, and its points (within `follow_room_margin_m`, 0.15 m) are left out, so the track does not move onto the furniture the walker passes ([How we know it works](#how-we-know-it-works)). What the robot did not see when it learned the room, for example something moved in later or a part of the room it only sees once it has driven on, is not left out ([ADR 5](../../../docs/decisions/0005-follow-the-walker-with-the-odometry.md)). When no `/odom` arrives for longer than about 1.5 s (`follow_lost_s`), the walker is lost.

In both modes, the empty room is only used while `/odom` shows the robot within 5 cm and about 6° of where it learned it (the heading in the odometry can drift a little while the robot stands still). Once it has moved, the node reports nobody and warns until the room is learned again (robot parked, path clear, `relearn_background`). Without any `/odom`, the robot is taken to be parked.

One exception, in driving mode: when the walker is lost after the robot has moved, the tracker looks for them again (`searching` in the estimate). It looks on the walker's line (where across the path they were seen most often), 0.5 m to either side, within the watched length of the path from the robot, and leaves out the room placed in the odom frame. It follows each group of points there from scan to scan, and takes one for the walker once seen in 5 scans in a row: at once within 1 m of where the walker was lost, further away only once it has walked 0.2 m along the path from where it was first seen (in 5 scans in a row), so that furniture the robot did not see while it learned the room is not taken. If more than one fits, it takes none. The robot stands meanwhile, and drives on once the walker has stood beside it again ([`walker_follower`](../walker_follower/README.md)). `relearn_background` or `mode static` ends the search.

## In RViz

While RViz (or anything else) listens, the node shows what it sees in each scan:

- on `/lidar_person_tracker/markers`, the watched strip, in blue, and the points it found people from: green for one person, orange when there are more (not measured);
- on `/lidar_person_tracker/panel`, a short status panel in the top right corner of the view: where the walker is along the path and how fast (or "Nobody", "2 people"), the steps counted since the room was learned, and "Following" while the robot drives after the walker: in driving mode, the tracker has the walker's points and the odometry shows the robot drove more than 10 cm in the last 2 s. Nothing while the robot stands, in the start box for example; a pause of a second at a turn of the walk keeps it. While it learns the empty room, or once the robot has moved without a walker to look for, it says so instead.

The panel needs `rviz_2d_overlay_plugins` (`rosdep install` installs it): RViz's own text markers draw every space several letters wide.

It draws the strip and the points in the `walking_path` frame, which it places on the scan's frame (`base_scan` on the TurtleBot3): the same point, turned so that x runs along the path, the same way as `position_m`, and y points away from the path. Seen from above, the path then lies across the screen below the robot, whichever way the robot faces it.

The RViz layout comes with `walk_session`, together with the session's panel: `ros2 launch walk_session session.launch.py rviz:=true`. For the tracker alone: `rviz2 -d $(ros2 pkg prefix walk_session)/share/walk_session/rviz/full.rviz`.

## Tests

`colcon test --packages-select lidar_person_tracker` runs the tests and the lint. The tests use made-up scans; they check the logic, not the accuracy on the real LiDAR.

Without ROS, from this folder: `PYTHONPATH=. python3 -m pytest test/test_tracker.py test/test_steps.py test/test_odometry.py test/test_view.py test/test_replay.py` (needs `numpy` and `pytest`).

If `colcon test` fails with a `pytest` plugin error, a newer `pytest` installed with `pip --user` is clashing with the one of ROS. Run `PYTHONNOUSERSITE=1 colcon test`, or remove it with `pip uninstall pytest`.

## Replay a recording

Record `ros2 bag record -o walk_test /scan /odom /person/state` on the robot, then try other settings at home:

```bash
ros2 run lidar_person_tracker replay_bag ~/walk_test path_distance_m=1.2 facing_angle_rad=3.14159
```

It prints what the tracker would have said every half second, how many scans showed 0, 1, 2 ... people, and how many steps it counted. Add `--csv walk_test.csv` to also write every scan (people, position, speed, spread of the feet, steps, following, robot moved, searching) to a file, for plots. Add `--mode driving` to try the driving mode on a recording with `/odom`. The options go after the settings.

## Manual test on the real robot

Setup: robot parked 1 to 3 m from a straight walking line of at least 5 m, facing it; `turtlebot3_bringup` running on the robot; the launch command above running on the laptop.

1. Keep the path clear and start the node. Expected: "Empty room learned" after about 2 seconds, then `detected: false` on `/person/state`.
2. Stand on the line in front of the robot. Expected: `people_count: 1`, `position_m` near 0, `speed_mps` near 0. Shift your weight from foot to foot. Expected: `steps` stays the same.
3. Take two steps to the robot's left, then go back to the middle and take two steps to its right. Expected: `position_m` goes up, back near 0, then down.
4. Walk past the robot at a normal pace, in both directions. Expected: `people_count` stays 1; `speed_mps` about 0.5 to 1.5 m/s while walking, positive towards the robot's left, near 0 at the turns; `steps` goes up by one with each step.
5. Put a chair on the line, stand on the line 1.5 m from it: the chair stands in for a second person ([ADR 8](../../../docs/decisions/0008-one-person-runs-it-alone.md)). Expected: `people_count: 2`, position and speed `NaN`. Take the chair away.
6. Stand right next to the robot, closer than 0.5 m. Expected: `detected: false`.
7. Put a chair on the line. Expected: it counts as a person. Call `ros2 service call /lidar_person_tracker/relearn_background std_srvs/srv/Trigger`. Expected: after 2 seconds, `detected: false`.
8. Unplug the LiDAR or stop the bringup. Expected: a "No LiDAR scan" warning within a few seconds.
9. Leave the robot parked for 10 minutes with the node running. Expected: no "robot has moved" warning. If it comes, the heading in the odometry drifted: note how much (`ros2 topic echo /odom`) and raise `parked_rad`.
10. Record `ros2 bag record /scan` during steps 2 to 5, and during a few walks past the robot, filmed with a phone on a stand. The steps counted in the videos check the step count. Compare steps per minute, not the number of steps: the tracker only sees the part of the walk inside the watched zone.

### Driving mode

Setup: as above, with the camera side of the robot towards the path (`facing_angle_rad`), the mode switched with `ros2 param set /lidar_person_tracker mode driving` while the robot is parked, [`drive_guard`](../drive_guard/README.md) running on the robot, and `ros2 run turtlebot3_teleop teleop_keyboard --ros-args -r cmd_vel:=/drive_guard/cmd_vel` to drive the robot slowly along the path, beside the walker, with the default speed limits. The walker drives it, with the laptop in their hands.

1. Before the walker comes, drive the robot 20 cm forward. Expected: a warning that the robot has moved, and `detected: false`. Call `relearn_background` with the path clear.
2. With the robot parked, let the walker walk in front of it. Expected: "Following the walker" in the log; no "Following" in the panel in RViz while the robot stands.
3. Drive beside the walker at about their speed, forward, then backward on the walk back. Expected: "Following" in the panel within about a second of driving off; `people_count: 1` all along; `position_m` changes only as much as the gap between the robot and the walker; `speed_mps` is the walker's speed, not the difference to the robot's.
4. Stop the robot while the walker walks on. Expected: `position_m` grows; `speed_mps` stays the walker's speed.
5. Let the walker step out of the LiDAR's view while the robot drives. Expected: within about 1.5 s "Walker lost", then "looking for the walker again on their line"; the panel in RViz no longer says "Following".
6. Come back to the path where you left it and stand there. Expected: within about 0.5 s "Following the walker". Then step out again, and come back 2 m further along the path, walking. Expected: followed again once you have walked a few steps on the path, not while you stand.
7. With a chair standing right beside the path before the room is learned, drive beside the walker past it. Expected: in RViz, only the walker's points are green, the chair's stay grey, and `people_count: 1` follows the walker on past the chair.
8. Record `ros2 bag record /scan /odom` during steps 3 to 7, and replay it with `--mode driving` to set `follow_radius_m`, `follow_lost_s`, `follow_room_margin_m` and the `refind_` settings.

## How we know it works

From replays of lab recordings, the robot parked: one walker tracked through every pass, never lost in the middle of the zone; standing still, the position steady within ±0.01 m and the speed at 0; nobody in the empty room; a second person who walked in gave two people. Steps on the straight parts: 0.39–0.52 m per step, 90–107 per minute, none while standing. In the final demo, beside the driving robot, the 9 and 8 steps of the two walks were the same as a count by hand (the last one is unsure: a wheel broke); more walks were not compared. While the robot drove: the walker 0.1–0.4 m ahead of it, at 0.15 m/s over the floor, the robot's speed (the odometry takes the robot's own movement out), until the odometry stopped for 2.5 s over the Wi-Fi. Lost after the robot had moved, someone was found again each of the 12 times in four lab recordings, within 1 m of where the walker was lost; not always the walker ([ADR 5](../../../docs/decisions/0005-follow-the-walker-with-the-odometry.md)). In the simulation (`comes_back`), the walker was found again 2 m from where they were lost, once they walked.

Where it fails:

- Steps while turning at the ends are mostly not counted.
- Steps shorter than about 0.15 m (`step_min_move_m`) are not counted: a slow or shuffling walker can take steps that short.
- Scans where the points spread over more than 1 m (a second person or an object right next to the walker) are skipped.
- Far from the path the walker gives few points: 4–14 at 1–2 m. At 2.5–3.5 m, where the beams are 6.5–9 cm apart, it was not tested, so park the robot 1–2 m from the path.
- After the robot has driven, something still on the walker's line that it did not see while it learned the room (a bag on the floor) is taken for the walker when it is within 1 m of where they were lost; until the room is learned again, the walker is not followed.
