# walker_follower

Drives the robot beside the walker, a little ahead of them, from what the LiDAR tracker says ([ADR 1](../../../docs/decisions/0001-robot-drives-beside-the-walker.md)). It runs on the laptop and sends its commands to [`drive_guard`](../drive_guard/README.md) on the robot, which stops the robot when they stop arriving.

| | Name | Type |
| --- | --- | --- |
| Reads | `/person/state` | `gait_interfaces/PersonState` |
| Reads | `/odom` | `nav_msgs/Odometry`, for the heading |
| Publishes | `/drive_guard/cmd_vel` | `geometry_msgs/TwistStamped` |

- `walker_follower/follower.py`: the logic, without ROS.
- `walker_follower/follower_node.py`: the ROS 2 node around it.
- `config/params.yaml`: all parameters, with their meaning.

## How it drives

The walking path runs along the robot's side, and the robot drives straight along it, forward or backward, holding its heading (below). Its speed along the path:

> the walker's speed + 0.5 /s × (how far the walker is from where they should be)

The walker should be 0.3 m behind the robot, in the direction they walk. The first part keeps the robot at the walker's speed without falling behind; the second closes the gap when it grows or shrinks.

| What the walker does (default settings) | What the robot does |
| --- | --- |
| Found by the tracker, walks up to the robot, or stands more than 0.6 m from its middle along the path | Stands still |
| Has stood still beside it, within 0.6 m of its middle along the path, for 2 s | Stands still, ready |
| Then walks faster than 0.1 m/s | Drives along, until it is 0.3 m ahead of them, then at their speed |
| Stops | Slows down and stops 0.3 m ahead of them |
| Turns round at the end of the path | Drives back past them, beside the path, to be 0.3 m ahead on the walk back |
| Walks faster than 0.2 m/s | Drives at 0.2 m/s and falls behind |
| Not seen for less than 0.5 s | Keeps its speed |
| Not seen for 0.5 s | Stops |
| Lost by the tracker, or the tracker is not following anybody | Stops at once; once found again, waits for them to stand beside it |
| No message from the tracker for 0.5 s | Stops |
| The robot turns away from the path's direction while it follows, by itself or knocked | Turns back, at most 0.1 rad/s |

Standing beside the robot first means it does not drive towards a walker who comes up to it along the path, and starts from where the walker wants to start. Until 2026-12-07 it started on the first walk, the walk up to it included: in both lab runs (2026-12-02) it drove towards the walker while they were still on their way. Replayed through this version, it stood still while they came in, and was ready once they had stood beside it. In the four [simulation](../walk_simulation/README.md) scenarios it was ready 2.5 s after the tracker found the walker, and each run went as before. The walker gives the start by standing, so no command from the laptop is needed ([ADR 8](../../../docs/decisions/0008-one-person-runs-it-alone.md)).

The speed changes by at most 0.4 m/s per second; a stop is immediate. The follower needs the tracker in driving mode: it drives only while `PersonState.following` is true, and the tracker can only find the walker while the robot stands where it learned the empty room ([ADR 5](../../../docs/decisions/0005-follow-the-walker-with-the-odometry.md)). Once the walker is lost, park the robot, keep the path clear and call `relearn_background`.

### Holding the heading

On the robot, it turned by itself while it drove: about 4° per metre, 44° in the first run ([First run on the robot](#first-run-on-the-robot-2026-12-02)), towards the walker's line. So while it follows, the follower turns it back to the heading it had in the odometry while it stood where it found the walker, which is the path's direction for the tracker ([ADR 9](../../../docs/decisions/0009-the-follower-holds-the-heading.md)):

> turn = 1 /s × (how far it is turned from that heading), at most 0.1 rad/s; none within 1°

| Situation | Turn |
| --- | --- |
| Following, the odometry arriving | Back to the heading |
| Before it drives, stopped because the walker is not seen, walker lost | None |
| No odometry for 0.5 s | None; the log says `No odometry: not holding the heading` |
| `hold_heading:=false` in the launch command | None, as before 2026-12-07 |

Within 1° it sends no turn, so the robot does not get a tiny turn on every scan, and `drive_guard` sees a plain stop. With a drift of 4° per metre, it stays turned by about that 1°: in the tests, 8 cm off its line after 4.8 m, against 20° and 0.83 m without holding the heading. What it has already moved sideways stays. In the [simulation](../walk_simulation/README.md), where the robot keeps its line, a short turn sent straight to `/cmd_vel` in the middle of the `demo` walk knocked it by 14°: it was back to 3° after 3 s and within 1° after 5 s, 8 cm nearer the path. With `hold_heading:=false`, the same knock left it turned by 18°, 0.78 m nearer the path 20 s later. The `follow`, `in_the_way` and `leaves` scenarios ran as before.

The robot drives at most 0.22 m/s (0.21 m/s measured), so getting ahead again after a turn is slow: it has to cover twice the lead, 0.6 m, at the difference between its speed and the walker's. Behind or beside the walker, the camera still sees the legs, from another angle.

Limits of this first version:

- It does not keep the side distance to the path: it holds its heading, but does not come back to its line, so it must be placed parallel to the path.
- It does not know where the path ends.
- It does not notice a walker who comes at the robot from the side, and `drive_guard` only looks ahead and behind: in the simulation (2026-12-01) they met.
- While driving, the tracker cannot tell a second person right next to the walker apart (ADR 5).

## Run

From the `walk_session` launch file, with the path on the robot's left (`-1.5708` on its right), and `turtlebot3_bringup` and [`drive_guard`](../drive_guard/README.md) running on the robot:

```bash
ros2 launch walk_session session.launch.py follow:=true facing_angle_rad:=1.5708 rviz:=true
```

`follow:=true` starts the tracker in driving mode and starts this node. `hold_heading:=false` keeps it from turning the robot, as before 2026-12-07. The node refuses to start when the path is not at the robot's side (`facing_angle_rad` more than 10° from ±1.5708).

The robot's sensors and the follower's commands to the guard go over ROS 2 between the laptop and the robot. If the laptop sees none of the robot's topics although `ping` reaches it, the Wi-Fi does not pass the multicast messages by which ROS 2 finds the other computers (the lab network, 2026-12-02). Then, in every terminal of the laptop:

```bash
export ROS_STATIC_PEERS=<robot IP>
export FASTRTPS_DEFAULT_PROFILES_FILE=<ros2_ws>/fastdds_peers.xml
ros2 daemon stop    # once: the daemon keeps what it found before
```

Without the profile only the first four ROS programs on the robot are found: the guard was not, and the robot did not move while the follower sent commands.

The log says what it does: `Waiting for the walker to stand beside the robot`, `Ready: walk when you like`, `Driving beside the walker`, `Stopped: walker not seen`, `Stopped: the tracker does not follow the walker`, `Stopped: no walker state for ... s`, `No odometry: not holding the heading`.

To see it drive, without a robot, run it in the simulation: [`walk_simulation`](../walk_simulation/README.md). To see what it would send on a recording, replay a driving recording in a second terminal, on another `ROS_DOMAIN_ID` than the robot's: `ros2 bag play lab_driving_1 --topics /scan /odom`, and `ros2 topic echo /drive_guard/cmd_vel`.

## Tests

`colcon test --packages-select walker_follower` runs the tests and the lint. The tests drive a simple model of the robot beside a made-up walker: the robot drives and turns at the speeds it is asked for, at once, the tracker sees the walker exactly, and the robot can be made to turn by itself while it drives, 4° per metre as on 2026-12-02. They check the logic, not how well it drives the real robot.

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

## First run on the robot (2026-12-02)

Path on the robot's right, recording `lab_follow_2` (110 s), the walker walking at 0.3–0.5 m/s, faster than asked in step 3:

| What happened | Result |
| --- | --- |
| Start | `Empty room learned`; the walker found 2.1 m away, `Driving beside the walker` 0.4 s later, while they walked up to the robot. Since 2026-12-07 it waits until they have stood beside it |
| Walker faster than the robot | The robot at its 0.2 m/s, up to 1.1 m behind; it caught up when the walker stopped |
| Walker turns round | The robot drives backward with them within about 1 s |
| Walker stands | The robot stops 0.28–0.31 m ahead of them; commands within ±0.02 m/s once it stands, up to 0.09 m/s while it settles |
| Walker lost | Never, in 98 s of following |
| Heading | Turned 40° clockwise, towards the path, while only straight speed was sent: 0.56 m nearer the path after 10.7 m of driving. Real: the scans of the room, fitted onto the first one, show −44° at 108 s where the odometry shows −40°. Since 2026-12-07 the follower holds the heading |
| The guard | Stopped the backward drive four times at the same place, the longest for 12 s; turned by then, the robot backed towards something beside its start. The guard's log, on the robot, says what it saw |

Not yet run: steps 6 (walker out of view), 8 (Ctrl+C while driving) and 9 (Wi-Fi off). The first try did not drive at all: the laptop did not find the guard ([Run](#run)).

## Manual test on the real robot

Setup: the path on the robot's left, 1–2 m from it, straight and clear for at least 4 m in front of and behind the robot; the robot parallel to it. `turtlebot3_bringup` and `drive_guard` running on the robot, the launch command above on the laptop. Written for one person alone, the walker ([ADR 8](../../../docs/decisions/0008-one-person-runs-it-alone.md)): carry the laptop, with the launch terminal in front. To stop the robot: stop walking, press Ctrl+C, or lift it. Walk slowly, at about 0.1–0.15 m/s.

1. Start with the path clear. Expected: `Empty room learned`; the follower says `The tracker does not follow the walker`; the robot stands.
2. Walk up to the robot along the path, from about 2 m, and stand beside it, within 0.5 m of its middle. Expected: `Following the walker` (tracker), `Waiting for the walker to stand beside the robot`; the robot stands while you walk up; 2 s after you stand, `Ready: walk when you like`.
3. Walk slowly along the path, towards the robot's front. Expected: within about a second `Driving beside the walker`; the robot gets about 0.3 m ahead of you and then stays there, at your speed.
4. Stop. Expected: the robot slows down and stops, about 0.3 m ahead of you.
5. Turn round and walk back. Expected: the robot drives backward, passes you beside the path, and is ahead of you again after a few seconds.
6. Step off the path and out of the LiDAR's view while it drives. Expected: the robot stops within about half a second; `Stopped: walker not seen`, then `Walker lost`.
7. Walk faster than 0.2 m/s. Expected: the robot drives at 0.2 m/s at most and falls behind.
8. While it drives, press Ctrl+C in the laptop's launch terminal. Expected: the robot stops.
9. While it drives, switch off the laptop's Wi-Fi. Expected: the robot stops within about half a second (the guard: `Stopped: no command for 0.5 s`).
10. The heading: before step 3, tape a line on the floor along the robot's side. After step 5, once it stands: expected parallel to the tape within about 5°, and not turning to and fro while it stands. Then steps 3–5 again with `hold_heading:=false`: how far it turned shows what the correction takes away (40° after 10.7 m on 2026-12-02).
11. Record `ros2 bag record /scan /odom /tf /tf_static /person/state /drive_guard/cmd_vel /cmd_vel` during steps 3–7, and film steps 3–5 from the side with a phone on a stand: the gap to the walker sets `lead_m` and `gap_gain_per_s`.
