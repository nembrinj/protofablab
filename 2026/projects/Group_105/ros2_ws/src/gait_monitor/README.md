# gait_monitor

ROS 2 camera adapter around the existing `walk_analysis` library. See the
[workspace guide](../../README.md) for installation, a combined session launch,
local webcam configuration, and tests without ROS.

| Direction | Topic | Type |
| --- | --- | --- |
| Input | `/camera/image_raw/compressed` (configurable) | `sensor_msgs/CompressedImage` |
| Output | `/gait/steps` | `gait_interfaces/StepEvent` |
| Output | `/gait/state` | `gait_interfaces/GaitState` |
| Output | `/gait/health` | `std_msgs/String` |

`pipeline.py` preserves acquisition timestamps and manages model resets;
`worker.py` bounds inference work; `monitor_node.py` owns ROS input/output and
the health timer. Measurement logic lives in `walk_analysis.streaming`.

Run only camera processing on a ROS computer with an existing image topic:

```bash
ros2 launch gait_monitor camera.launch.py model_dir:=/absolute/path/to/models
```

Add `start_camera:=true camera_device:=/dev/video0` for a local USB camera.
All model choices from the existing adapter are configurable using `model:=...`;
optional backends still require their existing dependencies and weights.
