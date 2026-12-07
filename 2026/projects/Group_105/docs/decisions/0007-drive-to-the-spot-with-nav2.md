# 7. The robot drives to its spot with Nav2, on a map made beforehand

- Status: accepted
- Date: 2026-12-01

## Context

The robot should come to its spot beside the walking path by itself, and drive away again after the session. It is also what still uses the wheels if driving beside the walker does not work. The course introduces SLAM (Cartographer) and Nav2 for this.

The spot has to be reached well: the follower keeps the heading the robot starts with ([ADR 1](0001-robot-drives-beside-the-walker.md), [ADR 9](0009-the-follower-holds-the-heading.md)), so a robot that stands 10 degrees off the path's direction drives 0.7 m to the side over 4 m.

## Decision

- **Map**: a person drives the robot around the room once with teleop, through the guard, and records `/scan /odom /tf /tf_static`. Cartographer builds the map from the recording. The drive starts on the spot, parallel to the path, so the spot is the origin of the map and does not have to be measured.
- **Drive**: our own launch file starts the seven Nav2 nodes that are needed, and `go_to_spot` sends the robot to a named spot. Nav2 runs on the laptop ([ADR 2](0002-what-runs-on-robot-and-laptop.md)).
- **Safety**: Nav2's commands go to `/drive_guard/cmd_vel` ([ADR 6](0006-a-guard-on-the-robot-stops-it.md)), never to `/cmd_vel`. Speeds stay below the guard's limits.
- **One driver at a time**: `go_to_spot` does not start a drive while any other node can send speed commands to the guard, for example the follower or teleop. It checks once, before the drive.
- **Arrival**: the spot counts as reached only when the robot stands, and `go_to_spot` checks the place again after it has settled.

## Consequences

- Each room needs a mapping drive once, and again when the furniture moves. The robot has to start on a known spot, because it is located from there.
- In the simulation ([`walk_simulation`](../../ros2_ws/src/walk_simulation/README.md)), five drives ended within 0.4 degrees of the spot's direction and within 0.2 m of it. Before the arrival was made slower and stricter, it was 10 degrees off while Nav2 saw 0.
- Nav2 compares the times in the robot's messages with the laptop's clock, so the two clocks have to agree. The other nodes do not need that. How closely: [`drive_to_spot`](../../ros2_ws/src/drive_to_spot/README.md#clocks).
- Wi-Fi stalls longer than 0.5 s stop the robot (guard), and Nav2 then goes on or tries again.

## Alternatives considered

- **Placing the robot by hand**: what we do until the lab has a map. Not what the project brief asks for: the robot has to move to a suitable position.
- **`turtlebot3_navigation2`**: its settings for the Burger are written for an older Nav2, and it sends the commands to `/cmd_vel`, past the guard.
- **The complete `nav2_bringup`**: starts more than is needed (docking, routes, a collision monitor on the laptop), and the same remapping of the commands would have to be made in its settings.
- **`slam_toolbox`**: maps as well; Cartographer is the one of the course and of the TurtleBot3 packages.
- **Making the map while driving to the spot**: no map of the room beforehand, but also no known spot.
