# drive_to_spot

Drives the robot to a named spot in a room, for example its place beside the walking path, with Nav2 on a map made beforehand ([ADR 7](../../../docs/decisions/0007-drive-to-the-spot-with-nav2.md)). It runs on the laptop. The speed commands go to [`drive_guard`](../drive_guard/README.md) on the robot.

| | Name | Type |
| --- | --- | --- |
| Reads | `/scan`, `/odom`, `/tf`, `/tf_static` | from `turtlebot3_bringup` |
| Publishes | `/drive_guard/cmd_vel` | `geometry_msgs/TwistStamped` |
| Offers | `navigate_to_pose` | `nav2_msgs/action/NavigateToPose` |

- `launch/mapping.launch.py`, `config/mapping.lua`: the map, with Cartographer.
- `launch/navigation.launch.py`, `config/nav2.yaml`: Nav2.
- `drive_to_spot/go_to_spot.py`: sends the robot to a spot and waits.
- `maps/<map>/`: `map.yaml` and `map.pgm` from Cartographer, and `spots.yaml` with the spots.

## Make a map

1. Park the robot on the spot beside the path, parallel to it: this is the origin of the map.
2. Record while driving slowly around the room with teleop through the guard, back to the spot, with nobody walking around: `ros2 bag record -o lab_map_1 /scan /odom /tf /tf_static`. Alone, stand still while the robot drives, and walk only while it stands: in the first lab drive, a person walking along made walls double.
3. Build the map from the recording, on a `ROS_DOMAIN_ID` without a robot:

```bash
ros2 launch drive_to_spot mapping.launch.py use_sim_time:=true    # terminal 1
ros2 bag play lab_map_1 --clock                                   # terminal 2
ros2 run nav2_map_server map_saver_cli -f <folder>/map            # when the replay has ended
```

Live, with the robot, it is the same without the replay and without `use_sim_time`. Then write `spots.yaml` next to the map: `start: {x_m: 0.0, y_m: 0.0, yaw_deg: 0}`, and `home`, where the robot waits. To read a place: drive the robot there while `navigation.launch.py` runs, and `ros2 run tf2_ros tf2_echo map base_footprint`.

## Drive

```bash
ros2 launch drive_to_spot navigation.launch.py map:=simulation start:=home rviz:=true
ros2 run drive_to_spot go_to_spot simulation start
```

`map` is a folder in `maps/`, or its full path; it has no default, so that the spots of another room are never used. A new folder in `maps/` is only found after `colcon build --packages-select drive_to_spot`. `start` is the spot the robot stands on: that is where it takes itself to be. In the simulation, add `use_sim_time:=true` to the launch and start the robot at home: `ros2 launch walk_simulation simulation.launch.py robot_x:=3.8 robot_y:=-0.7 robot_yaw:=3.14159`.

| Situation | What happens |
| --- | --- |
| Reached | `0.14 m and 0.1 degrees from start, as the robot sees it`; ends with 0 |
| Another node can drive the robot (follower, teleop) when it starts | `Not driving: walker_follower can drive the robot too`; ends with 1 |
| Ctrl+C, a kill, a closed terminal | The drive is cancelled, the robot stops |
| Nav2 dies while driving | The guard stops the robot after 0.5 s; `Not reached: Nav2 has gone` once ROS has noticed (about 20 s) |
| Somebody stands in the way | Nav2 drives around them; nearer than 0.35 m ahead, the guard stops the robot |
| More than 0.2 m or 4 degrees from the spot | `Not on the spot`; ends with 1 |

Start the session (`walk_session`) only once the robot stands on the spot: the tracker learns the room where the robot is parked. Stop the session before the drive back.

## Clocks

Nav2 compares the times in the robot's messages with the clock of the laptop. In the simulation, with the laptop's clock shifted (2026-12-01):

| Laptop's clock, compared with the robot's | Result |
| --- | --- |
| Up to 1 s ahead or behind | Arrives as with equal clocks: 0.2–0.5 degrees off |
| 2 s ahead | Nav2 ends the drive at once, the robot does not move |

So before a drive, check the difference on the laptop, with the robot's drivers running: `ros2 topic delay /scan` has to stay well below 1 s, and not be negative by more than that. Otherwise set the robot's clock.

## Tests

`colcon test --packages-select drive_to_spot` runs the tests and the lint: the spots, and that Nav2's speeds and message types fit the guard. Without ROS, from this folder: `PYTHONPATH=. python3 -m pytest test/test_spots.py test/test_config.py` (needs `pytest` and `pyyaml`; with `../drive_guard` in `PYTHONPATH` as well, or the comparison with the guard is skipped).

## First runs, in the simulation (2026-12-01)

| What | Result |
| --- | --- |
| Map of the simulated room, from a recording of the four topics | Walls within 5 cm of where they are |
| Map from the first lab drive (2026-11-27, real robot) | The room can be made out; some walls are doubled (a short straight drive, a gap of 2.5 s in the odometry, a person walking) |
| Five drives between home and start, 6.5 m | 0.1–0.4 degrees and up to 0.17 m from the spot, in truth; 54–64 s each |
| First settings, before the arrival was made slower and stricter | 9.7 degrees off, while the robot saw 0 |
| A person standing on the way | Driven around, 0.75 m between the middles |
| Nav2 killed while driving at 0.18 m/s | `Stopped: no command for 0.5 s`; the robot stood within 1 s |
| Home → start → follow a walk (session) → home | Worked with the session stopped before the drive home. With the session running, follower and Nav2 both sent commands: `go_to_spot` now refuses |

## Manual test on the real robot

Setup: the guard's manual test passed; a map of the room; the clocks checked (above). Written for one person alone ([ADR 8](../../../docs/decisions/0008-one-person-runs-it-alone.md)): Ctrl+C in `go_to_spot`'s terminal at hand; last resort: lift the robot.

1. Park the robot on `home`, start `navigation.launch.py`. Expected: `Managed nodes are active`; in RViz, the scan lies on the walls of the map.
2. `ros2 topic info -v /cmd_vel`. Expected: one publisher, `drive_guard`.
3. `go_to_spot <map> start`. Expected: the robot drives at no more than 0.2 m/s and ends with the distance and the angle. Measure both from the side.
4. Back home, and Ctrl+C on the way. Expected: the robot stops, `Drive cancelled`.
5. Again, and step into its way, 1 m ahead. Expected: it drives around you or stops about 0.35 m before you.
6. Again, and close Nav2's terminal while it drives. Expected: the robot stops within a second.
7. With the session running with `follow:=true`, `go_to_spot`. Expected: `Not driving: walker_follower can drive the robot too`.
