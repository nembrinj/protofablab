# TurtleBot3 LiDAR person following (ROS 2 Jazzy)

## Behaviour
- Subscribes to `/scan` (`sensor_msgs/msg/LaserScan`).
- Clusters contiguous scan points.
- Uses compact-cluster geometry and leg-pair spacing as a *possible person* heuristic.
- Publishes `/cmd_vel` as `geometry_msgs/msg/TwistStamped`.
- Moves forward slowly only when the nearest candidate is more than 1.62 m away.
- Stops in the 1.5 m target band, when no candidate is found, or when scans time out.

This is a classroom prototype, not a dependable human-recognition or safety system.
It can mistake chair legs, furniture, or other objects for people. Use in a clear,
controlled area with a person supervising and an accessible emergency stop.

## Install in the existing workspace

Copy this package folder into:
`~/turtlebot3_ws/src/lidar_person_detection`

Then on the TurtleBot Raspberry Pi:

```bash
cd ~/turtlebot3_ws
source /opt/ros/jazzy/setup.bash
colcon build --packages-select lidar_person_detection
source install/setup.bash
```

Ensure the TurtleBot3 bringup is already running and `/scan` is publishing:

```bash
ros2 topic info /scan
ros2 topic info /cmd_vel
```

Confirm `/cmd_vel` is `geometry_msgs/msg/TwistStamped`. This package publishes
that type, matching the TurtleBot3 node configuration observed in this setup.

Run:

```bash
ros2 run lidar_person_detection lidar_node
```

Set parameters if needed:

```bash
ros2 run lidar_person_detection lidar_node --ros-args \
  -p target_distance:=1.5 \
  -p max_linear_speed:=0.08
```

## Safe first test
1. Put the robot on a clear floor with space ahead; keep a hand on the physical stop.
2. First test with the wheels raised or motor power disabled, and inspect logs.
3. Verify the scan orientation: angle zero must point forward (+X).
4. Verify `/cmd_vel` message type and that no other node is publishing velocity commands.
5. Only then test on the floor at low speed with a stationary adult several metres ahead.
6. Stop immediately if it turns or moves unexpectedly.

The detector uses only a simple leg-pair geometric heuristic. Validate and tune
cluster thresholds against the actual LDS-02 scan before relying on motion.
