# gait_monitor

Counts the walker's steps in the camera's frames. A pose model finds the hips, knees and ankles in each frame, and a step is counted when the feet open wide and close again. It runs on the laptop.

https://github.com/user-attachments/assets/10e81bf6-b2a9-4e99-9794-53b5382889be

| | Name | Type |
| --- | --- | --- |
| Reads | `/camera/image_raw/compressed` (`image_topic`) | `sensor_msgs/CompressedImage` |
| Publishes | `/gait/steps` | `gait_interfaces/StepEvent`, one per step, at the time of the frame where the feet were furthest apart |
| Publishes | `/gait/state` | `gait_interfaces/GaitState`, one per frame: whether the legs were seen, steps so far, steps per minute, model |
| Publishes | `/gait/health` | `std_msgs/String`: `ok`, `no_pose`, `legs_unavailable`, `stale_timestamp`, `camera_timeout` or `error` |

- `gait_monitor/pipeline.py`: one frame → legs and steps, without ROS.
- `gait_monitor/worker.py`: runs the model beside the node, on the newest frame; frames it has no time for are skipped.
- `gait_monitor/monitor_node.py`: the ROS 2 node around them.
- `config/params.yaml`: all parameters, with their meaning.
- The pose models and the step count itself are in [`walk_analysis`](../../../walk_analysis_with_camera/README.md) (`pose_models.py`, `streaming.py`).

## Run

With the whole session, see the [workspace README](../../README.md#run-a-session-by-hand). Alone, with a camera already sending frames:

```bash
ros2 launch gait_monitor camera.launch.py model_dir:=/absolute/path/to/models
```

Add `start_camera:=true camera_device:=/dev/video0` for a webcam plugged into this computer.

The model is YOLO11n Pose, because the camera on the robot sees the walker only from the hips down, where MediaPipe often finds no one ([ADR 11](../../../docs/decisions/0011-the-camera-finds-the-legs-with-yolo.md)). Others work with `model:=...`, for example `yolov8n` or `lite` (MediaPipe Lite), with their own libraries and weights ([model guide](../../../walk_analysis_with_camera/docs/MODELS.md)).

To see what YOLO finds, draw its points on a recording's video (`demo.sh` makes the video), in the camera's environment:

```bash
yolo pose predict model=<models>/yolo11n-pose.pt source=<recording>/<name>_camera.mp4 save=True project=/tmp/skeleton
```

It writes `/tmp/skeleton/predict/<name>_camera.avi`: the hips, knees and ankles joined by lines, without the steps counted.

## How it counts steps

Seen from the side, the ankles are furthest apart when a foot lands, and pass each other while the other leg swings. One step is counted each time the feet open wide and close again (algorithm `ankle_spread_v2`), the same idea as the LiDAR's step count:

1. In each frame, the distance between the ankles along the image is divided by the length of the walker's leg in the image (hip to knee to ankle), so the distance to the camera does not matter. It is smoothed over 0.08 s.
2. A step begins when the feet are at least 0.18 leg lengths apart, and 0.10 more than when they were closest.
3. It is counted when the feet close to 60 % of their widest (or 0.10 less), or after 0.6 s below their widest.
4. Two steps less than 0.25 s apart count as one.

| Situation | Result |
| --- | --- |
| The walker crosses the camera's view from the side | One step each time a foot lands |
| The legs come into view with the feet already apart | That step is not counted: its start was not seen |
| The legs are hidden or out of view for more than 0.5 s | A step already seen wide open counts; then the count starts again once the feet close |
| The pose model swaps the left and right ankle | No extra step: only the distance between them counts |
| The walker walks towards or away from the camera | Steps missed: the feet barely separate in the image |

The settings suit small steps, from about 0.2 m. For healthy walkers only, `spread_open: 0.25` and `min_rise: 0.15` ignore more jitter of the pose points while standing.

## How we know it works

| Tried on | Result |
| --- | --- |
| Made-up ankle tracks (`walk_analysis_with_camera/tests/test_streaming.py`) | Every step counted once; none while standing |
| Looped frames of a side-view walk of known rhythm, 100 steps per minute, with MediaPipe Lite | 96–101 steps per minute |
| The final demo on the robot, two walks | The legs seen in 78 % and 58 % of the moving time, 9 and 4 steps counted there; the LiDAR has 13 and 8 for the whole walks; beside the robot these are 9 and 8, as counted by hand |
| Three earlier walks beside the robot | The legs seen in 48–79 % of the frames. Over 49 s without a break, 51 steps per minute against the LiDAR's 23: the two do not agree, and these walks were not counted by hand |

So the camera's count is a second opinion, shown beside the LiDAR's, not the main number. Live, with RViz on the same laptop, the model judged 67 % of the frames.

## Tests

`colcon test --packages-select gait_monitor` runs the tests and the lint. Without ROS: `python scripts/check_logic.py` from the project folder.

## Manual test on the real robot

Setup: the robot parked beside the path, the camera pointing at it from the side, with no window or bright light behind the path, and the legs in the picture from the hips down; `usb_cam` running on the robot, and the session with the camera on the laptop, its zone fitted to what the camera sees ([workspace README](../../README.md#run-a-session-by-hand)). A phone on a stand next to the robot, filming the path.

1. Stand in the camera's view, whole legs visible. Expected: `ros2 topic echo /gait/health` says `ok`, and `ros2 topic echo /gait/state --field legs_visible` prints `True`; `no_pose` or `legs_unavailable` when you step out.
2. Stand still for 10 s. Expected: `/gait/steps` prints nothing.
3. Walk across the whole view at your normal pace, 3 times; then 3 times slowly, with small steps. Count the steps of each walk on the phone's video. Expected: `ros2 topic echo /session/walk_summary` shows `camera_valid: true`, and the camera's steps per minute within ±5 % of your count.
4. Walk across the view, turn round in the middle, walk back. Expected: steps counted on both ways.
5. Walk towards the camera. Expected: few or no steps; this is the view the camera is not for.
