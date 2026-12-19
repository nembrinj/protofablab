# gait_monitor

Counts the walker's steps in the camera's frames. A pose model finds the hips, knees and ankles in each frame, and a step is counted each time a foot moves against the floor and stands again. It runs on the laptop.

https://github.com/user-attachments/assets/10e81bf6-b2a9-4e99-9794-53b5382889be

| | Name | Type |
| --- | --- | --- |
| Reads | `/camera/image_raw/compressed` (`image_topic`) | `sensor_msgs/CompressedImage` |
| Publishes | `/gait/steps` | `gait_interfaces/StepEvent`, one per step, at the time of the frame where the foot landed |
| Publishes | `/gait/state` | `gait_interfaces/GaitState`, one per frame: whether the legs were seen, steps so far, steps per minute, model |
| Publishes | `/gait/health` | `std_msgs/String`: `ok`, `no_pose`, `legs_unavailable`, `stale_timestamp`, `camera_timeout` or `error` |

- `gait_monitor/pipeline.py`: one frame → legs and steps, without ROS.
- `gait_monitor/step_rules.py`: the rules that can count the steps, behind one call.
- `gait_monitor/worker.py`: runs the model beside the node, on the newest frame; frames it has no time for are skipped.
- `gait_monitor/monitor_node.py`: the ROS 2 node around them.
- `config/params.yaml`: all parameters, with their meaning.
- The pose models and the step count itself are in [`walk_analysis`](../../../walk_analysis_with_camera/README.md) (`pose_models.py`, `foot_motion.py`, `streaming.py`).

## Run

With the whole session, see the [workspace README](../../README.md#run-a-session-by-hand). Alone, with a camera already sending frames:

```bash
ros2 launch gait_monitor camera.launch.py model_dir:=/absolute/path/to/models
```

Add `start_camera:=true camera_device:=/dev/video0` for a webcam plugged into this computer.

The model is YOLO11n Pose, because the camera on the robot sees the walker only from the hips down, where MediaPipe often finds no one ([ADR 11](../../../docs/decisions/0011-the-camera-finds-the-legs-with-yolo.md)). Others work with `model:=...`, for example `yolov8n` or `lite` (MediaPipe Lite), with their own libraries and weights ([model guide](../../../walk_analysis_with_camera/docs/MODELS.md)).

### See it on a recording's video

`demo.sh` makes a video of each recording, `<name>_camera.mp4`. Two commands draw on it, in the camera's environment:

```bash
# the legs, and each step as it is counted
python -m walk_analysis.video_steps <recording>/<name>_camera.mp4 --model-dir <models> --output-dir /tmp/steps
# only what YOLO finds
yolo pose predict model=<models>/yolo11n-pose.pt source=<recording>/<name>_camera.mp4 save=True project=/tmp/skeleton
```

| Command | Writes |
| --- | --- |
| `video_steps`, by Matin Mahmoudzadeh | `..._debug.mp4`: the legs, the steps so far, steps per minute, and a curve of how fast the feet move against the floor, with a green line at each step. `..._skeleton.mp4`: only the legs. Two tables: the steps, and every frame. `--algorithm ankle_spread` counts with the older rule, without the curve |
| `yolo pose predict` | `/tmp/skeleton/predict/<name>_camera.avi`: the hips, knees and ankles joined by lines |

`video_steps` judges every frame, so it can count more steps than the live system, which skips frames while it is busy. The clip at the top of this page is from such a video.

## How it counts steps

A foot on the floor moves in the picture exactly as the floor around it does, also when the robot drives or turns. A swinging foot does not. One step is one swing (algorithm `foot_motion`, by Matin Mahmoudzadeh, [ADR 12](../../../docs/decisions/0012-the-camera-counts-steps-by-foot-motion.md)):

1. The ankles the model finds give a box around the feet. They only have to be roughly right.
2. Between two frames, it measures how each part of the picture moved (optical flow). The motion of the picture beside the walker is the camera's own, and is taken off.
3. What is left is the motion of the feet, in shank lengths (knee to ankle) per second, so the distance to the camera does not matter. It takes the fastest 10 % of the box.
4. A foot moves from 1.0 on. It stands again below 0.6 for 0.5 s, or once the motion falls under 40 % of its fastest, because the next foot lifts. If the motion reached 1.2, that was a step, at the time of the landing.
5. Two steps less than 0.5 s apart count as one, or less than 40 % of the usual time between steps.

| Situation | Result |
| --- | --- |
| The walker crosses the camera's view from the side | One step each time a foot lands |
| The walker stands, and the robot drives or turns | No step |
| The pose model swaps the ankles, or puts both on one foot | No extra step: they only place the box |
| The legs are hidden or out of view | No steps: nothing to measure |
| More than 120 steps per minute | Steps missed: they are less than 0.5 s apart |
| The laptop is busy, and fewer than about two thirds of the frames are judged | Steps missed: the frames are too far apart |
| Walking towards or away from the camera | Not tested |

`algorithm:=ankle_spread` (in the session, `camera_algorithm:=ankle_spread`) counts with the rule used in the final demo instead: the ankles open wide and close again. It also counts while the walker stands, when the ankle points jump.

## How we know it works

| Tried on | Result |
| --- | --- |
| Made-up pictures of two feet on a floor (`walk_analysis_with_camera/tests/test_foot_motion.py`) | Every step counted once; none while standing, also with the camera turning |
| A recording beside the robot, 27 clear steps counted by hand | 25 found, 2 others counted |
| The final demo's recording beside the robot, 9 steps there and 8 back by hand | 8 and 8 counted; 7 and 6 of them at a step of the LiDAR |

Both recordings show the same room, from the side. So the camera's count is a second opinion, shown beside the LiDAR's, not the main number. In the final demo itself, the camera still counted with `ankle_spread`. Live, with RViz on the same laptop, the model judged 67 % of the frames; the counts above are with only those frames.

## Tests

`colcon test --packages-select gait_monitor` runs the tests and the lint. Without ROS: `python scripts/check_logic.py` from the project folder.

## Manual test on the real robot

Setup: the robot parked beside the path, the camera pointing at it from the side, with no window or bright light behind the path, and the legs in the picture from the hips down; `usb_cam` running on the robot, and the session with the camera on the laptop, its zone fitted to what the camera sees ([workspace README](../../README.md#run-a-session-by-hand)). A phone on a stand next to the robot, filming the path.

1. Stand in the camera's view, whole legs visible. Expected: `ros2 topic echo /gait/health` says `ok`, and `ros2 topic echo /gait/state --field legs_visible` prints `True`; `no_pose` or `legs_unavailable` when you step out.
2. Stand still for 10 s. Expected: `/gait/steps` prints nothing.
3. Walk across the whole view at your normal pace, 3 times; then 3 times slowly, with small steps. Count the steps of each walk on the phone's video. Expected: `ros2 topic echo /session/walk_summary` shows `camera_valid: true`, and the camera's steps per minute within ±5 % of your count.
4. Walk across the view, turn round in the middle, walk back. Expected: steps counted on both ways.
5. Walk towards the camera, and compare its steps with your count. This view is not tested yet, and not the one the camera is for.
