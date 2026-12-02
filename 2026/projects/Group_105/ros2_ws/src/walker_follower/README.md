# walker_follower

Drives the robot beside the walker, a little ahead of them, from what the LiDAR tracker says ([ADR 1](../../../docs/decisions/0001-robot-drives-beside-the-walker.md)). It runs on the laptop and sends its commands to [`drive_guard`](../drive_guard/README.md) on the robot, which stops the robot when they stop arriving.

| | Name | Type |
| --- | --- | --- |
| Reads | `/person/state` | `gait_interfaces/PersonState` |
| Publishes | `/drive_guard/cmd_vel` | `geometry_msgs/TwistStamped` |

- `walker_follower/follower.py`: the logic, without ROS.
- `walker_follower/follower_node.py`: the ROS 2 node around it.
- `config/params.yaml`: all parameters, with their meaning.

## How it drives

The walking path runs along the robot's side, and the robot drives straight along it, forward or backward. It does not steer. Its speed along the path:

> the walker's speed + 0.5 /s × (how far the walker is from where they should be)

The walker should be 0.3 m behind the robot, in the direction they walk. The first part keeps the robot at the walker's speed without falling behind; the second closes the gap when it grows or shrinks.

| What the walker does (default settings) | What the robot does |
| --- | --- |
| Stands, found by the tracker, has not walked yet | Stands still |
| Walks faster than 0.1 m/s | Drives along, until it is 0.3 m ahead of them, then at their speed |
| Stops | Slows down and stops 0.3 m ahead of them |
| Turns round at the end of the path | Drives back past them, beside the path, to be 0.3 m ahead on the walk back |
| Walks faster than 0.2 m/s | Drives at 0.2 m/s and falls behind |
| Not seen for less than 0.5 s | Keeps its speed |
| Not seen for 0.5 s | Stops |
| Lost by the tracker, or the tracker is not following anybody | Stops at once |
| No message from the tracker for 0.5 s | Stops |

The speed changes by at most 0.4 m/s per second; a stop is immediate. The follower needs the tracker in driving mode: it drives only while `PersonState.following` is true, and the tracker can only find the walker while the robot stands where it learned the empty room ([ADR 5](../../../docs/decisions/0005-follow-the-walker-with-the-odometry.md)). Once the walker is lost, park the robot, keep the path clear and call `relearn_background`.

The robot drives at most 0.22 m/s (0.21 m/s measured), so getting ahead again after a turn is slow: it has to cover twice the lead, 0.6 m, at the difference between its speed and the walker's. Behind or beside the walker, the camera still sees the legs, from another angle.

Limits of this first version:

- It does not keep the side distance to the path: the robot drives along its own line, so it must be placed parallel to the path.
- It does not know where the path ends.
- It does not notice a walker who comes at the robot from the side, and `drive_guard` only looks ahead and behind: in the simulation (2026-12-01) they met.
- While driving, the tracker cannot tell a second person right next to the walker apart (ADR 5).

## Run

From the `walk_session` launch file, with the path on the robot's left (`-1.5708` on its right), and `turtlebot3_bringup` and [`drive_guard`](../drive_guard/README.md) running on the robot:

```bash
ros2 launch walk_session session.launch.py follow:=true facing_angle_rad:=1.5708 rviz:=true
```

`follow:=true` starts the tracker in driving mode and starts this node. The node refuses to start when the path is not at the robot's side (`facing_angle_rad` more than 10° from ±1.5708).

The log says what it does: `Waiting for the walker to walk`, `Driving beside the walker`, `Stopped: walker not seen`, `Stopped: the tracker does not follow the walker`, `Stopped: no walker state for ... s`.

To see it drive, without a robot, run it in the simulation: [`walk_simulation`](../walk_simulation/README.md). To see what it would send on a recording, replay a driving recording in a second terminal, on another `ROS_DOMAIN_ID` than the robot's: `ros2 bag play lab_driving_1 --topics /scan /odom`, and `ros2 topic echo /drive_guard/cmd_vel`.

## Tests

`colcon test --packages-select walker_follower` runs the tests and the lint. The tests drive a simple model of the robot beside a made-up walker: the robot drives at the speed it is asked for, at once, and the tracker sees the walker exactly. They check the logic, not how well it drives the real robot.

Without ROS, from this folder: `PYTHONPATH=. python3 -m pytest test/test_follower.py` (needs `pytest`).

## First replay (2026-11-28)

The first driving recording (2026-11-27, path on the robot's left) replayed through the tracker, this node and the guard, in the VM. The robot in the recording did not get these commands; they show what the follower would have asked for:

| Walker, in the recording | Follower |
| --- | --- |
| Found 1.9 m ahead, walking up to the robot at up to 0.7 m/s | Forward at 0.2 m/s to meet them, then backward with them |
| Standing 0.33 m ahead of the robot for about 5 s | Stands, within ±0.07 m/s |
| Walking along the robot's front at 0.1–0.3 m/s, for 13 s | Forward at 0.2 m/s, to get 0.3 m ahead (the robot in the recording drove at 0.15 m/s, so the walker stayed ahead of it) |
| Lost when the odometry stopped for 2.5 s (Wi-Fi) | Stop |

The guard passed every command unchanged, and sent a stop when the scans stopped during the same stall.

## Manual test on the real robot

Setup: the path on the robot's left, 1–2 m from it, straight and clear for at least 4 m in front of and behind the robot; the robot parallel to it. `turtlebot3_bringup` and `drive_guard` running on the robot, the launch command above on the laptop. Written for one person alone, the walker ([ADR 8](../../../docs/decisions/0008-one-person-runs-it-alone.md)): carry the laptop, with the launch terminal in front. To stop the robot: stop walking, press Ctrl+C, or lift it. Walk slowly, at about 0.1–0.15 m/s.

1. Start with the path clear. Expected: `Empty room learned`; the follower says `The tracker does not follow the walker`; the robot stands.
2. Stand on the path beside the robot. Expected: `Following the walker` (tracker), `Waiting for the walker to walk`; the robot stands.
3. Walk slowly along the path, towards the robot's front. Expected: within about a second `Driving beside the walker`; the robot gets about 0.3 m ahead of you and then stays there, at your speed.
4. Stop. Expected: the robot slows down and stops, about 0.3 m ahead of you.
5. Turn round and walk back. Expected: the robot drives backward, passes you beside the path, and is ahead of you again after a few seconds.
6. Step off the path and out of the LiDAR's view while it drives. Expected: the robot stops within about half a second; `Stopped: walker not seen`, then `Walker lost`.
7. Walk faster than 0.2 m/s. Expected: the robot drives at 0.2 m/s at most and falls behind.
8. While it drives, press Ctrl+C in the laptop's launch terminal. Expected: the robot stops.
9. While it drives, switch off the laptop's Wi-Fi. Expected: the robot stops within about half a second (the guard: `Stopped: no command for 0.5 s`).
10. Record `ros2 bag record /scan /odom /tf /tf_static /person/state /drive_guard/cmd_vel /cmd_vel` during steps 3–7, and film steps 3–5 from the side with a phone on a stand: the gap to the walker sets `lead_m` and `gap_gain_per_s`.
