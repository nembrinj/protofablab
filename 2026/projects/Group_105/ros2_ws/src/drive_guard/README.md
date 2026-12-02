# drive_guard

Runs on the robot, between the speed commands and the TurtleBot3 driver. It passes the commands on, and stops the robot by itself when they stop arriving, when the LiDAR scans stop, or before something in the way. The TurtleBot3 driver keeps the last command it got, so a stop sent over Wi-Fi is not enough ([ADR 6](../../../docs/decisions/0006-a-guard-on-the-robot-stops-it.md)).

| | Name | Type |
| --- | --- | --- |
| Reads | `/drive_guard/cmd_vel` | `geometry_msgs/TwistStamped`, the commands for the robot |
| Reads | `/scan` | `sensor_msgs/LaserScan` |
| Publishes | `/cmd_vel` | `geometry_msgs/TwistStamped`, to `turtlebot3_bringup` |

- `drive_guard/guard.py`: the logic, without ROS.
- `drive_guard/guard_node.py`: the ROS 2 node around it.
- `config/params.yaml`: all parameters, with their meaning.
- `launch/guard.launch.py`: the node with its parameters.

## What it does

| Situation (default settings) | What reaches the wheels |
| --- | --- |
| A command arrives | The command, at once |
| No command for 0.5 s | Stop |
| No scan for 0.5 s, or none yet | Stop: the guard cannot see what is in the way |
| Driving forward, something nearer than 0.35 m ahead of the LiDAR, on a strip 0.3 m wide | No forward speed; turning still works. Backing away works. |
| The same behind, driving backward | No backward speed |
| Driving forward, and the scan does not show the way ahead: a gap wider than 30° without readings, within 70° of straight ahead | No forward speed, the same as above. Something has come too near for the LiDAR, or nothing sends its light back |
| The same behind, driving backward | No backward speed |
| Faster than 0.22 m/s, or turning faster than 1 rad/s | The limit instead |
| The guard is stopped: Ctrl+C, a kill, a dropped ssh session | Stop, then the guard ends |
| The guard dies without its own stop: `kill -9`, a crash | Its launch file starts it again, and the new guard sends a stop as it starts. Until then the robot keeps its last speed: 2.1 s after the kill on the robot, 0.45 s in the VM |

It sends a command to the driver for each command it gets, and on its own only when what may reach the wheels changes: one stop when the commands stop, so it does not keep sending stops while nothing drives the robot. It also sends the current command again when something new subscribes to `/cmd_vel`: what a guard sends before the driver has found it is lost, and after a restart that would be its stop. It takes only the newest command and does not ask for lost ones again, so after a Wi-Fi stall no old command arrives late. Times are taken on the robot when a message arrives; the clocks of the robot and the laptop do not matter.

Points nearer than 0.12 m are taken to be the robot itself. The LDS-02 measures nothing nearer than about 0.16 m, and only in its scan plane. In the recording of 2026-11-27, with something pushed against the robot, the readings ahead went 0.33 m, 0.19 m, 0.16 m, and then there were none, in a gap of 43–64°: so a wide gap counts as blocked. A leg in trousers (10 cm) leaves 35° or more; the widest gap in our other recordings was 25°. Two limits: something narrower than about 8 cm, such as a table leg, can still vanish when it comes that near; and where nothing sends the light back over 30° (glass, black surfaces, a hall larger than the LiDAR's reach) the robot does not drive.

The log says why it stopped: `Stopped: no command for 0.5 s`, `Stopped: no scan`, `Stopped: something ahead, 0.30 m`, `Stopped: cannot see ahead`, `Limited: over the speed limit`, and `Commands pass unchanged again` once they do.

## Run, on the robot

Build it in a workspace on the robot. It only needs `rclpy`, `geometry_msgs` and `sensor_msgs`, which the TurtleBot3 packages already need:

```bash
mkdir -p ~/group105_ws/src     # once; copy this package into src/
cd ~/group105_ws && colcon build --packages-select drive_guard
```

Then, next to `ros2 launch turtlebot3_bringup robot.launch.py`:

```bash
source ~/group105_ws/install/setup.bash
ros2 launch drive_guard guard.launch.py
```

Every speed command then goes to `/drive_guard/cmd_vel`. [`walker_follower`](../walker_follower/README.md) and Nav2 ([`drive_to_spot`](../drive_to_spot/README.md)) send there. For teleop:

```bash
ros2 run turtlebot3_teleop teleop_keyboard --ros-args -r cmd_vel:=/drive_guard/cmd_vel
```

Anything that still publishes on `/cmd_vel` directly bypasses the guard.

## Tests

`colcon test --packages-select drive_guard` runs the tests and the lint. The tests use made-up commands and scans.

Without ROS, from this folder: `PYTHONPATH=. python3 -m pytest test/test_guard.py` (needs `pytest`).

Checked in the VM on 2026-11-28 (another `ROS_DOMAIN_ID`, scans from a recording, commands from `ros2 topic pub`): the stop came 0.52 s after the last command; 0.5 m/s came out as 0.22 m/s; a hang-up (`SIGHUP`, as when ssh drops) and a kill (`SIGTERM`) each sent a stop before the guard ended.

Checked in the VM on 2026-12-02, the guard under its launch file, scans and commands from a test node: `kill -9` of the guard while driving at 0.05 m/s, with the commands stopping at the same moment. The new guard's stop arrived 0.45 s after the kill. Before the guard sent its command again to a new receiver, that stop was lost three times out of three. With the commands going on, as when the follower still runs: a stop, then they passed again 1.5 s later, once the new guard had scans.

Checked on the robot on 2026-12-02, steps 1–6 and 8–10 of the manual test below, all as expected:

| Step | Result |
| --- | --- |
| Before | `/scan` at 9.4 per second, longest gap 0.14 s: well under the guard's 0.5 s |
| 5, a wall | Stopped at 0.34 m ahead, and at 0.34 m behind when backing; backing away from the wall worked |
| 6, along a wall and past a person | No stop |
| 8, rolling at 0.2 m/s | Stopped at 0.34 m; at rest, the robot's front was about 0.26 m from the wall, by eye, so the LiDAR about 0.33 m: a few centimetres of rolling. `stop_distance_m` stays 0.35 m |
| 9, a box, then legs, pushed up to the robot | Stayed stopped; drove on once they were pulled away |
| 10, `kill -9` of the guard | The new guard ran 2.1 s after the kill (0.45 s in the VM): Python starts slowly on the Raspberry Pi. At 0.2 m/s the robot drives on about 0.4 m |

## Manual test on the real robot

Setup: `turtlebot3_bringup` and the guard running on the robot, as above. Written for one person alone, with the laptop in their hands ([ADR 8](../../../docs/decisions/0008-one-person-runs-it-alone.md)). Steps 1–4 and 10 with the robot on a box, its wheels in the air.

1. Start the guard. Expected: `Passing /drive_guard/cmd_vel on to /cmd_vel`.
2. Start teleop through the guard on the laptop and press `w` a few times. Expected: the wheels turn.
3. While they turn, end teleop with `kill -9` from another terminal, so it cannot send its own stop. Expected: the wheels stop within about half a second; `Stopped: no command for 0.5 s`.
4. Drive again, then press Ctrl+C in the guard's terminal. Expected: the wheels stop; `Guard stopped, robot stopped`. Again, closing the ssh window of the guard instead. Expected: the wheels stop.
5. On the floor, drive slowly (0.1 m/s) towards a wall. Expected: the robot stops about 0.35 m from the LiDAR to the wall, with `Stopped: something ahead, ... m`; `x` (backward) still moves it away. The same backward, towards a wall behind it.
6. Drive along a wall 0.3–0.5 m to the side, and past you, standing 1 m beside its way. Expected: no stop.
7. With the camera mount on the robot, drive forward and backward in open space. Expected: no stop. If it stops with `something ...`, the mount shows in the scan: note the distance in the log and raise `ignore_within_m`. If with `cannot see ...`, the mount hides that direction: it has to be moved out of the scan plane.
8. Measure how far the robot rolls after `Stopped: something ahead` at 0.2 m/s, to set `stop_distance_m`.
9. Drive at a box until the robot stops, keep pressing `w`, and push the box up to the robot, to about 10 cm. Expected: the robot stays stopped the whole time; the log goes from `something ahead` to `cannot see ahead`. Pull the box away. Expected: it drives on. Again with your legs instead of the box: one leg, then one foot on each side of its line. Wheels in the air for the first try.
10. End teleop. In a second ssh terminal on the robot, set up as for the guard, send a command, then kill the sender and the guard at once, so that neither can send a stop: `ros2 topic pub -r 10 /drive_guard/cmd_vel geometry_msgs/msg/TwistStamped '{twist: {linear: {x: 0.05}}}' & sleep 5; date +%s.%N; kill -9 $!; pkill -9 -f lib/drive_guard/guard_node`. Expected: the wheels turn, then stop about 2 s after the kill; the guard's terminal says `process has died`, then `Passing /drive_guard/cmd_vel on to /cmd_vel` again. From the time `date` prints to the time on the new `Passing` line is how long the robot drives on after a crash of the guard: 2.1 s on 2026-12-02.
