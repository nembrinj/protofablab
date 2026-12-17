# 6. A guard on the robot stops it when the commands stop

- Status: accepted
- Date: 2026-11-28, updated 2026-12-02 and 2026-12-11

## Context

The robot drives beside the walker ([ADR 1](0001-robot-drives-beside-the-walker.md)). The driving control ran on the laptop and sent speed commands over Wi-Fi; since 2026-12-11 it runs on the robot, while Nav2 and teleop still send theirs from the laptop ([ADR 2](0002-what-runs-on-robot-and-laptop.md)).

The TurtleBot3 driver keeps the last speed command it got, with no time limit. On 2026-11-27 in the lab, a stop sent from the laptop got lost over Wi-Fi and the robot drove on for about 7 m, until its driver was stopped by hand. The lab network failed twice that day. Nav2, which drives the robot to its spot ([ADR 7](0007-drive-to-the-spot-with-nav2.md)), sends its commands over the same Wi-Fi.

## Decision

A small node of ours, `drive_guard`, runs on the robot, between the commands and the driver. Every speed command for the robot goes to `/drive_guard/cmd_vel`; the guard passes it on to `/cmd_vel`, the driver's topic. It sends a stop by itself:

| Situation | What the guard does |
| --- | --- |
| No command for 0.5 s | Stops the robot |
| No LiDAR scan for 0.5 s | Stops the robot: it cannot see what is in the way |
| Something nearer than 0.35 m ahead of the LiDAR, on a strip 0.3 m wide, while driving forward | Stops forward driving; backing away and turning on the spot still work |
| The same behind, while driving backward | Stops backward driving |
| The scan does not show the direction it drives in: a gap wider than 30° without readings, within 70° of it | The same: something may be too near for the LiDAR |
| Faster than 0.22 m/s, or turning faster than 1 rad/s | Passes on the limit instead |
| Stopped with Ctrl+C, a kill, or a dropped ssh session | Sends a stop before it ends |
| Dies without its own stop (`kill -9`, a crash) | Its launch file starts it again, and the new guard sends a stop |

The scans come from the LiDAR on the same robot, so the obstacle stop does not depend on the Wi-Fi either. The guard uses only the newest command, and lost ones are not sent again, so after a Wi-Fi stall no old command arrives late. Its times are taken on the robot when a message arrives, so the clocks of the robot and the laptop do not matter.

## Consequences

- A Wi-Fi stall of more than 0.5 s stops the robot. In the first driving recording, a stall of 2.5 s also made the tracker lose the walker; the session then needs the robot parked and the room learned again. Such stalls were frequent in the lab, so the tracker and the follower moved to the robot ([ADR 2](0002-what-runs-on-robot-and-laptop.md)); the guard still covers Nav2 and teleop, and a follower that dies.
- The guard is one more thing to start on the robot, and its package must be built there. It only needs `rclpy`, `geometry_msgs` and `sensor_msgs`, which the robot already has.
- If the guard is not running, nothing drives the robot through it: the commands go nowhere. Teleop must be pointed at `/drive_guard/cmd_vel` too. Anything that still publishes on `/cmd_vel` directly bypasses the guard; `demo.sh` refuses to start when it finds one on the laptop or on the robot ([ADR 10](0010-one-command-starts-the-demo.md)).
- If the guard itself dies without its own stop (`kill -9`, a crash of Python), the driver keeps the last command until a new guard runs. Its launch file starts it again, and the new guard sends a stop as it starts, again once the driver has found it: 2.1 s after the kill on the robot's Raspberry Pi, where Python starts slowly (0.45 s in the VM). At 0.2 m/s the robot drives on about 0.4 m. If the launch file dies with it, nothing stops the robot ([ADR 8](0008-one-person-runs-it-alone.md)).
- The LDS-02 sees nothing nearer than about 0.16 m: something pushed against the robot vanishes from the scan (in the recording of 2026-11-27, and the first version of the guard would have driven on). So a wide gap in the scan counts as blocked. The 30° lie between the widest gap in the other 3,400 recorded scans (25°) and what a leg in trousers leaves (35°). The price: where nothing sends the light back over 30° (glass, black surfaces, a hall larger than the LiDAR's reach), the robot does not drive. Something narrower than about 8 cm can still vanish.
- Nothing below or above the scan plane is seen: a low step or a table top.
- The stop distance and the strip were first guesses: at 0.2 m/s the robot needs about 0.1 m to stop (one scan, then about 0.3 s and 4 cm of rolling, measured on 2026-11-27). On the robot on 2026-12-02 it stopped at 0.34 m from a wall at 0.2 m/s and rolled a few centimetres (by eye), so 0.35 m stays. Points nearer than 0.12 m are taken to be the robot itself; the camera mount sits just below the scan and does not show in it.

## Alternatives considered

- **The follower sends a stop when it ends**: it does, but that stop crosses the same Wi-Fi; this is what got lost on 2026-11-27.
- **`twist_mux` on the robot**: stops an input after a timeout, but is one more package to install on the robot, and the obstacle stop would still need a node of our own.
- **Only run the tracker and the follower on the robot, without a guard**: since 2026-12-11 they do run there ([ADR 2](0002-what-runs-on-robot-and-laptop.md)), but a crash of the follower, teleop or Nav2 would still leave the robot driving.
- **Add a time limit to the TurtleBot3 driver**: a change to someone else's code, which has to be kept up with every update of the driver.
- **Nav2's collision monitor**: needs Nav2 running on the laptop, over the same Wi-Fi.
