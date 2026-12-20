# gait_monitor

ROS 2 camera adapter around the existing `walk_analysis` library. See the
[workspace guide](../../README.md) for installation, a combined session launch,
local webcam configuration, and tests without ROS.


https://github.com/user-attachments/assets/10e81bf6-b2a9-4e99-9794-53b5382889be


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
The pose model is YOLO11n Pose (`model:=yolo11n`, [ADR 11](../../../docs/decisions/0011-the-camera-finds-the-legs-with-yolo.md)):
the camera on the robot sees the walker from the hips down, and YOLO finds legs
without the upper body, where MediaPipe often finds no one. The other choices of
the adapter work with `model:=...` (`yolov8n` for YOLOv8n Pose, `lite` for MediaPipe Lite), with their own
dependencies and weights.

To see what YOLO finds in a recording, draw its points on the recording's video
(`demo.sh` makes it), in the camera's environment:

```bash
yolo pose predict model=<models>/yolo11n-pose.pt source=<recording>/<name>_camera.mp4 save=True project=/tmp/skeleton
```

It writes `/tmp/skeleton/predict/<name>_camera.avi` (about a minute for 2 minutes
of video): the person's box, and the hips, knees and ankles joined by lines. It
shows what YOLO finds in each frame, not the steps counted.

## How it counts steps

Seen from the side, the ankles are furthest apart when a foot lands, and pass each other while the other leg swings. `walk_analysis.streaming` (algorithm `ankle_spread_v2`) counts one step for each time the feet open wide and close again, the same idea as the LiDAR step count:

1. In each frame, the distance between the ankles along the image, divided by the walker's leg length in the image (hip to knee to ankle), so the distance to the camera does not matter. Smoothed over 0.08 s.
2. A step begins when the feet are at least 0.18 leg lengths apart, and 0.10 more than when they were closest.
3. The step is counted when the feet close to 60 % of their widest (or 0.10 less), or after 0.6 s below their widest. It is timed at the widest frame.
4. Two steps less than 0.25 s apart count as one.

| Situation | Result |
| --- | --- |
| The walker crosses the camera's view from the side | One step each time a foot lands |
| The legs come into view with the feet already apart | That step is not counted: its start was not seen |
| The legs are hidden or out of view for more than 0.5 s | A step already seen wide open counts; then the count starts again from the feet closing |
| The pose model swaps the left and right ankle | No extra step: only the distance between them counts |
| The walker walks towards or away from the camera | Steps missed: the feet barely separate in the image |

The settings are in `config/params.yaml`, set for small steps (from about 0.2 m). For healthy walkers only, `spread_open: 0.25` and `min_rise: 0.15` ignore more jitter of the pose points while standing.

How we know it is accurate: not yet. The tests in `walk_analysis_with_camera/tests/test_streaming.py` use made-up ankle tracks. The whole session ran in ROS with MediaPipe Lite on looped frames of a public-domain side-view walk (Muybridge, 1887; 2 steps per 1.2 s) and a LiDAR replay: each walk had a valid camera count of 96–101 steps per minute, for 100 expected, and no step was missed between the first and the last. That shows the chain works, not the accuracy on real walks: the count has not been compared with a hand count yet (manual test step 3). On a recording from the robot in the lab (3 walks, about 24 s each, the camera from the hips down), YOLO11n found the legs in 48–79 % of the frames of each walk, YOLOv8n in 49–78 %, MediaPipe Lite in 22–53 %; the step counts of YOLOv8n and MediaPipe (5, 13, 18 and 6, 10, 12) differ from each other and from the LiDAR's (7, 8, 9). Over the 49 s where YOLO11n saw the legs without a break, it counted 51 steps per minute, YOLOv8n 50, the LiDAR 23.

## Manual test on the real robot

Setup: the robot parked beside the path, the camera at knee height pointing at the path from the side, with no window or bright light behind the path, and the legs in the picture from the hips down (tilt the camera up, or put the path further away), `usb_cam` running on the robot ([workspace guide](../../README.md)). On the laptop, the session with the camera (`with_camera:=true start_camera:=false model_dir:=...`, [`walk_session` README](../walk_session/README.md#run)), with the LiDAR's zone fitted to what the camera sees ([workspace guide](../../README.md#start-on-one-processing-computer)); otherwise no walk is valid. A phone on a stand next to the robot, filming the path.

1. Stand in the camera's view, whole legs visible. Expected: `ros2 topic echo /gait/health` says `ok`, and `ros2 topic echo /gait/state --field legs_visible` prints `True`; `no_pose` or `legs_unavailable` when you step out.
2. Stand still for 10 s. Expected: `/gait/steps` prints nothing.
3. Walk across the whole view at your normal pace, 3 times; then 3 times slowly, with small steps. Count the steps of each walk on the phone video. Expected: `ros2 topic echo /session/walk_summary` shows `camera_valid: true`, and `camera_steps` close to your count (first goal: steps per minute within ±5 % of the hand count, [architecture](../../../docs/architecture.md)).
4. Walk across the view, turn round in the middle, walk back. Expected: steps counted on both ways.
5. Walk towards the camera. Expected: few or no steps; this is the view the camera is not for.
