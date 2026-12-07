# walk_simulation

The robot beside the walking path in Gazebo, with a walking person, to try the whole chain without the lab: LiDAR scan → `lidar_person_tracker` → `walker_follower` → `drive_guard` → wheels, as a closed loop. It takes the place of the robot's side (`turtlebot3_bringup` and `drive_guard`); the laptop's side is the same as with the real robot.

- `worlds/walking_path.sdf`: the room, the path along x at y = 0, and the walker.
- `walk_simulation/walker.py`: where the walker and their feet are at each moment. One foot stands while the other swings, so the LiDAR sees the legs close up and spread out as in a real walk.
- `walk_simulation/robot_model.py`: the TurtleBot3 Burger of `turtlebot3_gazebo`, with the LiDAR of the lab robot.
- `walk_simulation/report.py`: compares a run with where the walker and the robot really were.
- `config/scenarios/`: what the walker does, one file each.

## Run

Needs Gazebo Harmonic, `ros_gz` and `turtlebot3_gazebo` (all for Jazzy), and runs on `ROS_DOMAIN_ID` 77 only: on the robot's own domain the commands would drive the real robot too, so the launch file refuses to start there. In two terminals:

```bash
# Terminal 1: the robot's side
export ROS_DOMAIN_ID=77
ros2 launch walk_simulation simulation.launch.py

# Terminal 2: the laptop's side, as with the real robot, plus use_sim_time
export ROS_DOMAIN_ID=77
ros2 launch walk_session session.launch.py follow:=true facing_angle_rad:=1.5708 use_sim_time:=true rviz:=true
```

| Argument of `simulation.launch.py` | Meaning |
| --- | --- |
| `scenario:=follow` | What the walker does: a file in `config/scenarios/`, without `.yaml` |
| `gui:=false` | No Gazebo window |
| `robot_x:=-2.6 robot_y:=-1.3 robot_yaw:=0.0` | Where the robot starts; by default on its spot beside the path, with the path on its left. To drive there with Nav2: [`drive_to_spot`](../drive_to_spot/README.md) |

The walker starts when the tracker has learned the empty room. Once the scenario is done, `ros2 service call /walker/start std_srvs/srv/Trigger` starts it again; restart both launch files if the robot has driven, as the tracker only learns the room where the robot is parked. When Gazebo cannot open its window on a virtual machine without a graphics card, start terminal 1 with `MESA_LOADER_DRIVER_OVERRIDE=llvmpipe GALLIUM_DRIVER=llvmpipe`.

| Scenario | The walker | What to expect |
| --- | --- | --- |
| `follow` | Comes in, stands, walks at 0.12 m/s, stops, walks on, turns and walks back, stands, walks too fast (0.4 m/s), stands. The follower's manual test on the real robot, steps 2–5 and 7 | The robot stays about 0.3 m ahead; passes the walker after the turn; falls behind when they are too fast |
| `leaves` | Walks, then leaves through the door | The robot stops about 0.5 s after the walker is out of sight; the tracker says `Walker lost` |
| `in_the_way` | Overtakes the robot and stands in its way | `drive_guard` stops the robot about 0.35 m before them |
| `demo` | The demo on the real robot: walks 2 m at 0.15 m/s, stands 6 s, walks on, turns and walks back, stands 6 s, turns and takes a few steps | The robot stays about 0.3 m ahead and stops with the walker; two walks with one stop each, `Take your time, start again when ready` spoken at each stop; then a third walk, which has not ended when the session is stopped; standing longer than 3 s at the end brings a third cue |

A scenario is a start and a list of legs: `{name: walks there, to: [-0.4, 0], speed_mps: 0.12}` or `{name: stops, wait_s: 6}`; places are `[x, y]` in metres. At its end, the first terminal prints how each leg went:

- *lead at end*: how far the robot's LiDAR was ahead of the walker, the way they last walked, over the leg's last second (wanted: 0.3 m);
- *tracker off by*: the largest difference between the tracker's position and the real one;
- *nearest*: the smallest distance between the middles of the robot and the walker;
- *seen*: the share of the tracker's messages that had the walker.

## The whole chain, and what differs in the lab

The laptop runs the same nodes with the same settings in both. One terminal per row, in this order:

| Step | Simulation, `export ROS_DOMAIN_ID=77` in each terminal | Lab, on the robot's `ROS_DOMAIN_ID` |
| --- | --- | --- |
| 1. Robot's side | `ros2 launch walk_simulation simulation.launch.py robot_x:=3.8 robot_y:=-0.7 robot_yaw:=3.14159` (starts at `home`) | On the robot, over ssh: `ros2 launch turtlebot3_bringup robot.launch.py`, and in a second terminal `ros2 launch drive_guard guard.launch.py` ([copy and build it there](../drive_guard/README.md#run-on-the-robot) first) |
| 2. Nav2 | `ros2 launch drive_to_spot navigation.launch.py map:=simulation start:=home use_sim_time:=true rviz:=true` | The same with `map:=<folder of the lab's map>`, without `use_sim_time`; the robot parked on `home` |
| 3. To the spot | `ros2 run drive_to_spot go_to_spot simulation start` | `go_to_spot <folder of the lab's map> start`; without a map: place it by hand |
| 4. Session | `ros2 launch walk_session session.launch.py follow:=true facing_angle_rad:=1.5708 use_sim_time:=true rviz:=true` | The same without `use_sim_time`, with `broker_host:=<IP of the computer with the dashboard>` |
| 5. The walk | The walker starts by themselves | Keep the path clear until `Empty room learned`, then walk, at 0.1–0.15 m/s |
| 6. Back | Stop the session, then `ros2 run drive_to_spot go_to_spot simulation home` | The same with the lab's map |

Also different in the lab:

| | Simulation | Lab |
| --- | --- | --- |
| Clock | One for all (`use_sim_time:=true`) | Robot's and laptop's, less than 1 s apart ([check](../drive_to_spot/README.md#clocks)) |
| Network | Inside one computer | Wi-Fi: a stall of 0.5 s stops the robot |
| LiDAR sees nothing | `inf` | `NaN`; all nodes leave both out |
| Map and spots | `maps/simulation` in the repository | Made once, from a mapping drive ([how](../drive_to_spot/README.md#make-a-map)) |
| Safety | None needed | Manual tests of `drive_guard` first, wheels in the air; the walker carries the laptop ([ADR 8](../../../docs/decisions/0008-one-person-runs-it-alone.md)) |

## What it shows, and what it does not

The robot model drives as it is told, so the simulation finds wrong logic and wrong signs, and lets the settings be compared under the same walk. The LiDAR has the rate (9.3 scans per second), the beams (245) and the noise (1.5 cm) of the lab robot, as measured in our recordings.

| Not simulated | Consequence |
| --- | --- |
| Wheel slip, and the robot turning by itself (about 4° per metre on the real robot) | The robot keeps its line here, so the follower's heading hold has nothing to correct; a short turn sent straight to `/cmd_vel` stands in for it ([`walker_follower`](../walker_follower/README.md#holding-the-heading)) |
| The camera | `gait_monitor` and the clips cannot be tried here; run the session without `with_camera:=true` |
| Wi-Fi stalls | Stop the laptop's side to see the guard act |
| Clothes, shoes and wide trousers in the scan | The step count and the tracker's points are cleaner here |
| A walker who reacts to the robot | The walker follows the scenario, and walks through the robot (no collision) |

So a run that works here is no proof that it works in the lab, and the manual tests of `walker_follower` and `drive_guard` still have to be done there.

## First runs (2026-12-01)

In the VM, the simulation ran at 99 % of real time with Gazebo's window open, and at 91–97 % with Nav2, the session and two RViz windows as well.

| Scenario | Result |
| --- | --- |
| `follow` | Lead at the end of each leg: 0.29–0.33 m while the walker walked at 0.12 m/s or stood. After the turn the robot was beside the walker after about 6 s and 0.3 m ahead again after about 15 s. At 0.4 m/s it fell 1.7 m behind, as expected at 0.2 m/s. The tracker's position was within 5 cm of the real one while the walker walked at 0.12 m/s |
| `leaves` | `Stopped: walker not seen`, `Walker lost` |
| `in_the_way` | The guard stopped the robot 0.31–0.34 m before the walker; the middles were 0.39 m apart |
| Walker steps sideways into the robot's line, right where it is (first version of `in_the_way`) | Not stopped in time: they met. The guard only looks ahead and behind, and the follower does not use the distance across the path |
| Follower killed while driving | `Stopped: no command for 0.5 s`; from 0.12 m/s, the robot stood within 0.8 s |

`demo`, headless, with the session (2026-12-07): walks of 27 s and 16 s, both measured, at 0.15 m/s, one stop each, spoken 3–4 s after the walker stood still; then a third cue while they stood at the end. Lead at the end of each leg 0.27–0.33 m, and 0.20 m after the walk back, when the robot was still getting ahead again.

## Tests

`colcon test --packages-select walk_simulation` runs the tests and the lint. They check the walking, the robot model, the report and the launch file, without Gazebo. Without ROS, from this folder: `PYTHONPATH=. python3 -m pytest test` (needs `pytest`, `numpy` and `pyyaml`; the launch test is skipped).
