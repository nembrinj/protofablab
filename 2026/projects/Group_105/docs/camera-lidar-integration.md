# Camera and LiDAR integration analysis

Group 105, 2026. Analysis date: 2026-11-28. Code baseline: `443870f`.
Status: migration proposal; the interfaces below are drafts.

This is the analysis before implementation. The camera package, streaming core,
shared messages, session comparison, and dashboard fields are now implemented;
see the [combined runtime guide](../ros2_ws/README.md) for the current code and
remaining hardware validation.

The camera experiment can join the existing ROS 2 Jazzy system through a new
`gait_monitor` package on the laptop. Reuse the pose adapters and keep the offline
ankle-lift counter as a comparison baseline. Add a streaming counter, camera
health reporting, and timestamped results before connecting camera measurements
to walk summaries and Grafana. Start with the robot parked, as in stage 1 of the
[architecture](architecture.md).

## Current project direction

The November 19–27 decisions supersede the mid-term design. The LiDAR now counts
steps itself; the camera supplies a second measurement and checks whether the
legs are in the picture. The proof of concept also plans recordings and clips of
flagged moments. A beat is later work; the robot drives to the path by itself with
Nav2 ([ADR 7](decisions/0007-drive-to-the-spot-with-nav2.md)).
See [ADR 1](decisions/0001-robot-drives-beside-the-walker.md),
[ADR 2](decisions/0002-what-runs-on-robot-and-laptop.md), and
[ADR 5](decisions/0005-follow-the-walker-with-the-odometry.md).

The robot supplies camera frames, LiDAR scans, and odometry. The laptop performs
pose estimation, LiDAR tracking, session management, and reporting. ROS 2 is the
interface between these components; MQTT connects session results to the
dashboard.

## What already works and what is missing

| Component | Implemented behavior | Integration gap |
| --- | --- | --- |
| [`walk_analysis.pose_models`](../walk_analysis_with_camera/src/walk_analysis/pose_models.py) | Eight checkpoint options, CPU adapters, normalized landmark output | Returns one selected pose without stable person identity; no ROS node or stream health |
| [`walk_analysis.tracking`](../walk_analysis_with_camera/src/walk_analysis/tracking.py) | MediaPipe extraction from saved videos | Reads complete files; timestamps are frame index divided by FPS |
| [`walk_analysis.cadence`](../walk_analysis_with_camera/src/walk_analysis/cadence.py) | Visibility checks, gap handling, ankle-lift candidates, offline cadence | Batch processing; no persistent streaming state or event identifiers |
| [Notebook 02](../walk_analysis_with_camera/notebooks/02_live_webcam_pose.ipynb) | Live pose overlays, model comparison, text diagnostics | No live step count or ROS publications; model times come from laptop processing |
| [`scripts/robot_camera.py`](../walk_analysis_with_camera/scripts/robot_camera.py) | Latest JPEG over an SSH-forwarded HTTP endpoint | No acquisition timestamp, frame sequence, ROS topic, or recording |
| [`lidar_person_tracker`](../ros2_ws/src/lidar_person_tracker/README.md) | Empty-room subtraction, walker position, speed, steps, odometry compensation, RViz | Camera field of view and target association still need calibration |
| [`walk_session`](../ros2_ws/src/walk_session/README.md) | LiDAR-based walks, stops, spoken stop cue, walk summaries | Reads only `PersonState`; no camera comparison, camera pause, or flagged-moment messages |
| [`session_reporter`](../ros2_ws/src/session_reporter/README.md) and [dashboard](../dashboard/README.md) | Per-walk JSON → Mosquitto → Telegraf → InfluxDB → Grafana | Camera fields, moment reports, clip links, and explicit end-of-session reports are absent |
| [`gait_interfaces`](../ros2_ws/src/gait_interfaces/msg/) | `PersonState` and `WalkSummary` | Planned `StepEvent`, `GaitState`, and `Moment` messages do not exist yet |

The camera HTTP script and robot-camera instructions were local, untracked files
at analysis time. Preserve them, along with the modified live notebook, when
preparing the migration branch.

## Integration findings

### Camera timing must come from acquisition

The HTTP endpoint can return the same latest JPEG more than once, and cannot say
when that frame was acquired. Notebook 02 assigns increasing timestamps when it
processes requests. Those timestamps support model execution but cannot align
camera events with LiDAR observations, walk boundaries, or future clips.

Use `/camera/image_raw/compressed` from `usb_cam` with the required image transport
plugin installed. Preserve the input header through pose processing and event
generation. The ROS `CompressedImage` definition specifies acquisition time and
the camera optical frame in that header. Verify the installed driver's actual
timestamp behavior and synchronize the robot and laptop clocks; ADR 2 records a
two-month clock error in the lab.
See the [ROS message definition](https://github.com/ros2/common_interfaces/blob/jazzy/sensor_msgs/msg/CompressedImage.msg)
and [usb_cam compression instructions](https://github.com/ros-drivers/usb_cam/tree/ros2#compression).

Convert source times to increasing, relative integer milliseconds for the
MediaPipe adapter while retaining the original ROS timestamp in results. Reject
duplicate/out-of-order frames; reset temporal processing when a bag loops or the
clock moves backward. Record processing latency separately.

### The offline detector needs a streaming counterpart

`detect_step_candidates` uses centered smoothing, future samples for prominence,
and strongest-first suppression across a segment. Calling it repeatedly on a
growing buffer can replace a previously returned event. A small synthetic check
returned left-foot frame 2 for a short prefix, then frame 6 for the complete
signal. Publishing both as permanent steps would overcount.

Build a ROS-independent streaming class with bounded history, a defined
confirmation delay, and event IDs. Emit each confirmed event once. Reset pending
events after tracking gaps, model changes, and time resets. Keep the offline
implementation available for comparisons.

The first streaming algorithm can retain ankle lift for continuity. Treat the
planned foot-separation signal, normalized by shin length, as a separate algorithm
to validate. An ankle-lift candidate precedes foot contact; LiDAR detects closing
after a wide-foot position. Event timestamps from the two algorithms are not
equivalent contact labels.

### Pose detection does not establish usable leg tracking

The adapters choose one pose rather than maintain a shared camera/LiDAR identity.
MediaPipe supplies heels and toes; the COCO adapters supply hips, knees, and ankles
with zero-score placeholders for missing foot landmarks. Native model scores have
different meanings. The offline candidate's prominence is a signal amplitude,
not a probability that a step is correct.

Publish separate indicators for a detected pose and usable legs. Check required
joints, finite coordinates, coordinates inside the image, model-specific score
thresholds, and gaps. Begin with one volunteer and full-body framing. Validate
the intended legs-only view before using its counts. The existing
[model guide](../walk_analysis_with_camera/docs/MODELS.md) records weak ankle
coverage in preliminary trials; it does not establish a winning model.

The LiDAR's `people_count == 1` is useful context but does not prove that the
selected camera pose belongs to that walker. The current messages lack the
geometry needed to project a LiDAR target into the image. Start with a controlled
single-person scene; later association needs camera calibration, sensor transforms,
and suitable target coordinates.

### Cadence comparisons need the same observation window

The offline camera estimates candidates per minute between the first and last
pose frames, including gaps and pauses. `WalkSession` divides LiDAR steps by time
spent moving. Directly comparing these values would mix two definitions.

Use session boundaries and a shared, explicitly defined valid interval for both
sensors. Keep the existing LiDAR summary and add camera steps, camera cadence,
and coverage separately. Report missing camera data as unknown, never zero steps.
Retain each sensor's raw events for evaluation; any context-filtered camera count
must be identified separately from camera-only results. Apply the project's ±5%
starting goal only against manual counts over the same interval.

### ROS transport needs bounded work and explicit health

Use compatible sensor QoS on the compressed-image subscription and a bounded
latest-frame slot for inference. A ROS callback should enqueue the latest frame
and return; one worker owns the detector. Measure dropped frames, inference time,
frame age, and coverage instead of allowing a queue of old frames to accumulate.
Use reliable delivery for confirmed step events and summaries, with identifiers
to detect duplicates or missing events.

ROS sensor QoS favors timely samples and uses best effort. A reliable subscriber
cannot connect to a best-effort publisher. Inspect the actual camera publisher
before setting the subscription; see the
[Jazzy QoS documentation](https://github.com/ros2/ros2_documentation/blob/jazzy/source/Concepts/Intermediate/About-Quality-of-Service-Settings.rst).
MediaPipe supports synchronous VIDEO processing or asynchronous LIVE_STREAM
processing that drops input while busy. The existing VIDEO adapter can run in a
worker using source timestamps; changing mode is not required just to accept live
frames. See the [MediaPipe Python examples](https://developers.google.com/edge/mediapipe/solutions/vision/pose_landmarker?tab=Python).

Detect stream silence with a timer that runs independently of inference. Distinguish
no frame, invalid image, no pose, and unusable legs. In the first observation
phase, camera loss marks camera measurements unavailable while LiDAR continues.
Before enabling the full camera-dependent session, implement the pause and spoken
feedback required by ADR 2. The current session input watchdog only logs a warning;
it does not implement that pause.

### Driving exposes additional session issues

Two one-off synthetic checks of the current session logic showed:

| Input | Result | Required change before stage 2 |
| --- | --- | --- |
| One walker moving at 0.20 m/s for 12 s, default configuration | No walk starts | Tune the 0.30 m/s start and 0.15 m/s stop thresholds for the documented 0.22 m/s robot limit |
| Lowered thresholds, floor speed 0.20 m/s, constant robot-relative position | Summary speed is 0.0 m/s; loss near the robot marks the walk unmeasured | Use a floor-fixed distance/position or integrate valid floor speed; revisit turn and exit logic |

In driving mode `PersonState.position_m` is relative to the robot, while
`speed_mps` is over the floor. `WalkSession` currently calculates distance from
the difference in `position_m` and uses its extrema for turns. Those quantities
can remain almost constant when the robot matches the walker. Camera migration
alone does not fix this coordinate mismatch.

Keep the first combined test parked. The stage 2 stop watchdog also remains a
separate requirement: the architecture records that a lost Wi-Fi stop command
allowed the robot to drive on in the November 27 lab test. Driving-mode LiDAR
tracking also cannot reliably identify a second person close to the walker.

## Proposed ROS boundary

```mermaid
flowchart LR
    C[Robot camera and usb_cam] -->|CompressedImage| G[Laptop gait_monitor]
    L[Robot LiDAR and odometry] --> T[Laptop lidar_person_tracker]
    T -->|PersonState| S[walk_session]
    G -->|StepEvent and GaitState| S
    S -->|WalkSummary| R[session_reporter]
    R --> M[Mosquitto and Telegraf]
    M --> D[InfluxDB and Grafana]
```

The initial change should add `gait_monitor` alongside the existing packages and
keep `walk_analysis` reusable outside ROS. Avoid copying the inference code into
the node. Either install the existing library into the ROS interpreter or package
it for colcon; document and verify that dependency. Split runtime dependencies
from notebooks, plotting, and video downloading. Resolve model paths from explicit
configuration rather than the checkout-relative defaults in `paths.py`.

The following additions to `gait_interfaces` are proposed for agreement between
the camera and session owners, as required by the architecture:

| Message | Proposed contents and meaning |
| --- | --- |
| `StepEvent` | Source-frame header at the candidate event, event ID scoped to a detector run, anatomical foot or unknown, algorithm identifier, signal prominence or another explicitly named quality measure |
| `GaitState` | Latest processed source-frame header, detector run ID, model and algorithm, pose detected, required legs visible, confirmed candidate count, cadence validity/value, time since last confirmed event |

Keep the pose backend and step algorithm separately identifiable. Define NaN and
validity rules, count reset behavior, event delay, QoS, and freshness limits in the
message comments before implementation. A heartbeat must not make an old image
appear newly acquired.

`walk_session` should own walk boundaries and associate delayed camera events by
their source times. It needs timestamped walk intervals and a bounded completion
delay to include camera events confirmed after a turn or exit. `WalkSummary`
currently carries only the time the end was noticed, which is insufficient for
an independent camera summarizer to reconstruct the exact interval.

Keep camera and LiDAR counts independent initially. Camera dropout should not
overwrite the existing LiDAR `measured` flag; add camera validity and coverage.
Do not average the counts or silently switch their meaning.

## Changes needed for Grafana

Grafana displays measurements; the ROS nodes calculate them. Extend the existing
reporting path rather than publishing frame-by-frame pose output directly to MQTT.

For each walk, add optional `camera_steps`, `camera_cadence_spm`,
`camera_valid`, `camera_coverage`, `camera_model`, and `camera_algorithm`, with a
documented coverage denominator. Preserve the current fields as LiDAR values.
Use the same patient ID, session ID, walk number, and interval for comparisons.

This requires coordinated edits to the ROS summary contract, session aggregation,
`session_reporter.walk_payload`, Telegraf's explicitly listed fields, and Grafana
queries. Add fields as optional during rollout so existing walk messages still
load. Separate model versions/algorithms when comparing historical results.

Recording, flagged moments, clip extraction, the clip web server, and the planned
`Moment` interface are another phase. In that phase, define recording ownership,
timestamps, file locations, and retention alongside the clip metadata.

## Migration sequence

1. Preserve the local camera changes and use the current ROS workspace as the
   base. Keep the existing LiDAR session runnable throughout the migration.
2. Add the streaming measurement core and draft messages. Test event confirmation,
   repeated/out-of-order frames, tracking gaps, time resets, and quality rules
   without ROS. Retain the offline baseline and its existing behavior.
3. Add `gait_monitor`: compressed-image decoding, the existing model adapter,
   latest-frame worker, ROS publications, parameters, and independent health timer.
   Start with MediaPipe Lite as the existing baseline, configurable by model path;
   select a final model after controlled framing tests.
4. Add robot `usb_cam` configuration and a laptop launch option. Start at the
   prototype's 640 × 480 resolution; select FPS and JPEG quality from observed
   latency and ankle coverage. Do not run the HTTP camera server and `usb_cam`
   against the same device simultaneously.
5. Run both sensors with the robot parked. Record synchronized `/scan`, `/odom`,
   camera images, and measurement topics for consented lab evaluation. Label the
   same visible walking interval by hand, including stops, turns, occlusion, and
   entry/exit. Measure candidate accuracy and delay as well as total counts.
6. Add session aggregation and camera comparison fields through MQTT to Grafana.
   Test missing camera data and camera-only, LiDAR-only, and combined validity on
   the same walks. Implement the ADR 2 pause before relying on the camera for
   session behavior.
7. Add recording and flagged clips. Address the driving coordinate mismatch,
   thresholds, and robot-local command watchdog before validating stage 2.

## Validation on this computer

The analysis used the current camera source and an isolated copy of the ROS
packages at `443870f`. The checkout subsequently moved to that same commit.

| Check | Result |
| --- | --- |
| ROS-independent LiDAR, odometry, steps, replay settings, session, reporter, and view tests | 127 passed using Anaconda Python 3.13.9, NumPy 2.3.5, pytest 8.4.2 |
| Camera cadence regression tests in the same run | 7 passed; 134 tests total |
| Camera cadence tests under an existing conda Python 3.12.16 environment | The same 7 passed |
| Batch candidate replacement, common vertical ankle motion, and slow driving/session checks | Reproduced integration limitations; synthetic checks, not validation on a person |
| Camera model/decoder tests and live inference | Not run: OpenCV and MediaPipe are absent from the inspected conda environments |
| ROS message generation, colcon build/lint, DDS/QoS, robot camera, dashboard containers, synchronized bag replay | Require the corresponding runtime; not validated here |

No runtime source code, ROS contracts, accepted decisions, or existing camera
experiments were changed in this analysis pass.

For local pure-Python checks, conda is suitable. For the integrated deployment,
use the project's Ubuntu 24.04 / ROS 2 Jazzy environment and the interpreter that
matches its ROS binaries. A separate system-Python virtual environment can hold
pose dependencies; check ROS imports and NumPy/OpenCV compatibility there before
building. The ROS guide explains why an arbitrary conda interpreter can be
incompatible with prebuilt ROS extensions:
[Using Python packages with ROS 2](https://github.com/ros2/ros2_documentation/blob/jazzy/source/How-To-Guides/Using-Python-Packages.rst).
