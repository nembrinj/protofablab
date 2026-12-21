# BallMate — green ball calibration and observation

Base: `ballmate_camera_rebuilt/BallMate.zip`, confirmed working by the operator
on the physical robot. No code from the old pre-rewrite BallMate or other teams
was copied into this release.

## Implemented scope

- Three independently saved green-ball profiles, selected in Connection and Steps.
- Stationary camera calibration at a measured distance, storing image position,
  radius, diameter, contour area, pixel count, circularity, fill and HSV quantiles.
- Observation repositioning, sound cue, stationary ball detection and a possible
  disappearance event. No subsequent search, docking, gate closing, collection,
  return, full mission or MediaPipe.

## All file changes

- `ball_vision.py` (new): numeric/profile validation; green HSV segmentation;
  profile-specific HSV margins; elliptical 3x3 morphology; circle, contour and
  ambiguity checks; calibration stability and HSV percentile aggregation;
  visible/missing frame tracking with time-based disappearance confirmation and
  video-gap reset. No funnel detection in ball mode.
- `observation.py` (new): `Observation` extends `Deployment` without modifying
  the latter. Separate state machines for ball calibration and observation;
  camera ownership checks, stationary acquisition, profile result publication;
  saved deployment context and invalidation on new exploration/servo/deployment
  or sensor frame/backwards-clock change; independent manually measured dummy
  user test; bare footprint; current-pose validation; previous map reuse only
  with matching origin and valid saved user; remembered gate footprint marked as
  occupied; candidate side positions; stationary bounded planning before arming
  the guard; checked left-turn/forward/left-turn route, travel-heading tolerance,
  turn overshoot and stall checks, bounded replans, sensor/clearance waits;
  fresh camera and stationary pose before asynchronous `/sound` service; green
  detection only during observation, zero wheel commands; camera cleanup on
  completion, Stop and errors; result and map snapshots. Observation does not
  reduce previous collision margins. Actual view of feet is not guaranteed.
- `camera_worker.py`: one mode dispatch added in `process_frame`; default
  `detect_funnel(image,cfg)` path unchanged, green mode calls the new detector.
  Existing ROS driver invocation, QoS, two threads, latest-frame slot, JPEG
  checks, header-age checks, rate, diagnostics and cleanup remain unchanged.
- `main.py`: imports the new validation/state machine; adds profile-file load,
  validated atomic save and save-error reporting, snapshot profile data, two
  authorized actions, observation settings persistence and validation; extends
  active-phase checking; adds both source modules and their config to the
  existing compressed remote source package; extends the existing SFTP preview
  to ball/observation, uses funnel reference.jpg only in deployment; accepts
  the two new actions via the existing local authenticated motion endpoint.
  SSH, bringup, sync, heartbeat, reconnect, and HTTP endpoint security unchanged.
- `robot_monitor.py`: constructs Observation instead of Deployment, dispatches
  two new start actions and handles their rejected starts; existing ROS sensor
  processing, publisher-count checking, status/heartbeat and shutdown unchanged.
- `dashboard.html`: adds green ball card in Connection and observation card in
  Steps; profile dropdowns synchronized; settings, confirmation and Stop buttons;
  ball calibration stats, observation target/pose/cue/visibility/event/frames;
  routes existing JPEG preview to the corresponding canvas; keeps deployment
  funnel statistics separate from ball detections; adds new active states and
  form routing; only new select style shared with existing numeric inputs.
  Full mission remains disabled. Existing controls are retained.
- `config.toml`: only appends `[ball]`, `[observation]`, `[observation.limits]`.
  All previous sections and parameters unchanged. Exact values below.
- `test_observation.py` (new): 21 tests for green ball recognition, profile
  validation/persistence, detector isolation, frame loss, safe planning, simulated
  standalone and saved-context missions, valid remembered gate, sensor stop.
- `README.md`: appended operator instructions and limitations for new steps.
- `CHANGELOG.md` (new): this log.

Unchanged byte-for-byte: `deployment.py`, `exploration.py`, `gate_servo.py`,
`velocity_guard.py`, `requirements.txt`, `start.sh`, `test_ballmate.py`,
`test_deployment.py`, `test_exploration.py`.

## New configuration (exact)
```toml
[ball]
# Profile data are measured observations stored in ball_profiles.json on the PC.
profile_slots = ["Profile 1", "Profile 2", "Profile 3"]
calibration_distance = 0.40
calibration_distance_limits = [0.20, 1.0]
calibration_frames = 15
calibration_timeout = 30.0
center_spread = 5.0
radius_fraction = 0.18
green_low = [32, 65, 35]
green_high = [95, 255, 255]
hue_margin = 10
sv_margin = 55
min_radius = 5.0
max_radius = 160.0
min_circularity = 0.68
min_fill = 0.60
calibration_center_fraction = 0.30
ambiguity_ratio = 0.65
visible_frames = 3
lost_seconds = 1.5

[observation]
# Distance is from turning axis to the saved user point, not to the feet.
distance = 0.50
side_angle = 40.0
speed = 0.07
turn_speed = 0.30
# Standalone test: put a stationary dummy user directly ahead, measure this distance.
manual_user_distance = 0.85
radius = 1.5
candidate_extra_distances = [0.0, 0.10, 0.20, 0.30]
candidate_extra_angles = [0.0, 15.0, 30.0]
position_tolerance = 0.04
travel_heading_tolerance = 0.035
heading_tolerance = 0.10
planning_timeout = 25.0
operation_timeout = 120.0
observe_seconds = 60.0
sound_service = "/sound"
# ROBOTIS Sound service BUTTON1 is a short cue, not a continuous ON tone.
sound_value = 4
sound_timeout = 5.0
[observation.limits]
distance = [0.50, 1.0]
side_angle = [25.0, 70.0]
speed = [0.035, 0.12]
turn_speed = [0.20, 0.30]
manual_user_distance = [0.55, 1.4]
observe_seconds = [10.0, 120.0]
```

## Verification and limits

- 96 original tests + 21 new tests = 117 passed locally.
- Python compilation, Bash syntax, JavaScript syntax, compressed remote source
  compilation verified. Browser DOM and forms tested with a mocked API; the
  container's Chromium policy blocked direct localhost navigation. Real local
  HTTP behavior remains covered by the existing tests.
- Simulated observation used a synthetic free map, dummy user and mocked sound,
  not physical hardware. Green ball images were synthetic; actual HSV range,
  actual view, sound service/firmware behavior and stopping distance are not
  yet verified on this robot.
- At 0.50 m requested distance existing user/footprint/rotation margins can
  force 0.60 m or farther; the robot must not drive to an unsafe target.
- `ball_profiles.json` is generated on the PC after successful calibration;
  it contains measured data and is intentionally not supplied empty in the ZIP.

## Ball search (following the verified observation build)

Authorized scope: ball search and location memory, less-observed viewpoints, sound 1 on success and sound 3 on exhausted search; use sound 1 for the observation cue. No docking, pickup or automatic full mission.

- `ball_search.py` (new): extends Observation without modifying its original module. Retains the user, gate and grid at successful observation completion, invalidates reuse on sensor frame/time reset, other steps or pose change. Ends observation when the existing possible-shot event is confirmed, closes camera, and waits for explicit Search start. Independent search creates a new local map with the measured dummy user in front. Uses existing guard, freshness, geometric swept footprint, gate marking and speed bounds. Starts the existing ball-mode ROS camera; checks the saved gate direction first if present. Uses left turns and 360-degree sweeps split into equal sectors at most the requested angle; stops, checks odometry stillness, waits for stationary captures using receipt minus maximum allowed camera header age, confirms 3 of 5 unique fresh frames with consistent center and radius. Candidate while moving triggers stationary check; unconfirmed candidate resumes interrupted motion, with at most one such interrupt between regular scans. No video or sensor data means zero velocity and bounded recovery; no empty sector inferred from missing data. Samples 25/40 cm candidate viewpoints in 12 directions, one per control tick; requires reachable known-free straight path, valid swept turning space, user and gate clearance, unvisited position. Ranks by ray-cast estimated newly visible cells, then clearance, then shorter travel; stops rays at obstacles or first unknown cell. If gain is zero still tries a safe unvisited position because 2D map cannot prove visual coverage. Timeout starts after first usable frame. On confirmed ball: store median pixel coordinates/radius, approximate world position, robot pose, odom frame, reference image, gate and user; `ball_location.json` and `ball_reference.jpg` in per-operation robot cache. Projection uses CameraInfo focal length when valid, otherwise configurable assumed horizontal FOV, apparent-size distance and configurable unmeasured extrinsics. Sound request is asynchronous; report service success separately from actual audio; no sound on emergency stop. Stops camera, closes motion lease and retains successful map. No automatic docking/pickup.
- `config.toml`: only existing changed value is `[observation] sound_value` 4 -> 1. New `[search]`: radius 1.5 m; speed .07 m/s; turn speed .30 rad/s; rotation step 30 deg; settle 1 s; timeout 120 s; standalone user distance .85 m; 5 frames / 3 confirmations; center spread 12 px; radius fraction .20; viewpoint distances [.25,.40] m; 12 directions; minimum separation .20 m; approximate camera FOV 60 deg; camera yaw and forward/left offsets 0 until measured; coverage range 1.5 m; ray step 10 deg; found_sound 1; not_found_sound 3. Dashboard limits: radius 1–2 m, speed .035–.12 m/s, turn speed .20–.30 rad/s, rotation 15–30 deg, settle 1–3 s, timeout 30–240 s, dummy distance .55–1.4 m. All old camera, servo, geometry, sensor and link settings remain unchanged.
- `main.py`: import new subclass/validator; use expanded active phase set for request and cancellation gating; validate/persist only search settings; validate saved profile; add search status configuration, include search config/module in compressed SSH source; allow existing preview transport and control endpoint to serve search. SSH transport, timing, camera transfer mechanism, profile storage and old branches otherwise unchanged.
- `robot_monitor.py`: instantiate BallSearch instead of Observation; dispatch search request and report rejection using existing error path. No sensor subscription, Bringup, clock, monitor cadence or watchdog changes.
- `dashboard.html`: new search block below observation, profile selector synchronized with prior selectors, independent test option, settings form, start/stop interlocks, state and error routing, preview canvas, scan/viewpoint counts, estimated position and sound status; draw sampled directions and estimated ball on existing map; observation hint updated to direct operator to next step. No change to existing styles, refresh or preview rates.
- `test_ball_search.py` (new): 18 tests for confirmation, duplicates, inconsistent hits, projection, occlusion, limits, embedded source, found/not found audio, turn/scan, relocation, sensor and video loss, saved gate first, saved context and standalone gating. Motion simulated, not physical.
- `README.md`: new search usage and caveats.

Unchanged byte-for-byte: `ball_vision.py`, `camera_worker.py`, `deployment.py`, `exploration.py`, `gate_servo.py`, `observation.py`, `velocity_guard.py`, `start.sh`, `requirements.txt`, all four previous test files. 135 local tests passed (117 previous + 18 new); JavaScript syntax and embedded Python source checked. Hardware, actual field of view, sound acoustics and true ball coordinates still unverified.

## Observation final turn settling (2026-12-13)

Base: `ballmate_search/BallMate.zip` (135 tests). Report: stopped with `Robot moved after reaching observation pose` and a physical heading error of approximately 5–10 degrees. The previous code captured the reference pose at the zero-velocity command, before the robot and odometry had settled. The exact physical cause (coast vs delayed/noisy odometry) has not been measured.

- `observation.py`: final facing turn only, requested stopping tolerance 0.10 -> 0.035 rad (~2 degrees); proportional gain 0.9 -> 0.8 and minimum commanded angular speed 0.12 -> 0.08 rad/s. Maximum remains the existing configured turn speed (default 0.30 rad/s). Small clockwise residuals within the existing 0.10 rad acceptance are not corrected by a full left turn. A detected overshoot near the goal enters settling rather than immediately raising an exception.
- Added `Settling observation pose` active phase. Commands zero; verifies fresh LiDAR, odometry and map, current footprint clearance, total displacement <= existing 0.04 m and yaw change <= 0.20 rad relative to the zero command. Reference is fixed only after existing stationary check (0.5 s, measured linear <= 0.01 m/s, angular <= 0.05 rad/s) and stable odometry (window reset on changes > 0.01 m or 0.02 rad, stale sensor/map or blocked clearance). Up to two small remaining left corrections when error is > 0.035 and <= 0.20 rad; each uses existing checked turning logic. If settled heading error exceeds existing 0.10 rad tolerance, stop with measured error instead of doing a full corrective circle. Ongoing movement check after settled pose retains 0.04 m / 0.10 rad and now reports measured displacement and yaw. Camera starts only after settled pose is confirmed; existing additional stationary camera-start check remains. Initialize new state per observation. Other turns (including ball search), approach path, watchdog, guard and prior steps unchanged.
- `config.toml`: five new observation-only keys `final_turn_tolerance=0.035`, `final_turn_min_speed=0.08`, `final_turn_gain=0.8`, `final_turn_settle_max_yaw=0.20`, `final_turn_max_corrections=2`. No previous values modified; melody 1 retained.
- `dashboard.html`: register new phase as busy/active so controls remain locked and Stop is available.
- `test_observation.py`: five new simulation tests: delayed odometry at final stop, excessive settling motion, small left correction, real motion after confirmed pose, large residual overshoot without full circle. Existing test bodies unchanged. 140/140 tests passed (135 existing + 5 new).
- `README.md`: document final-turn settling and diagnostic interpretation. No other files changed; no physical test performed.

## Ball tracking in shadows and false shot prevention

Base: `ballmate_observation_settle/BallMate.zip`. User reported observation completed after about half a second of visible detection while the physical ball stayed in view. The supplied final dashboard screenshot (cropped visible camera region, not original full-resolution ROS frame) reproduces the failure with the reported Profile 1 HSV quantiles: V=35 splits the green contour (largest circularity 0.597, below 0.68); V=25 restores circularity about 0.81. This does not establish the cause of every intermittent miss on the robot.

- `ball_vision.py`: profile-based V lower bound uses the new `tracking_min_value` rather than `green_low[2]`; the profile's own lower quantile minus the unchanged SV margin still applies. No change to H/S, morphology, circle/radius/fill/circularity/ambiguity or calibration. This affects observation and search, not funnel. `BallPresence` requires `missing_frames` consecutive distinct misses rather than `visible_frames`, and any valid detection immediately resets the missing count and `lost` flag. Arming remains three consecutive hits; interruption handling unchanged.
- `config.toml`: add `tracking_min_value=25` (old floor 35), `missing_frames=8` (old 3), change `lost_seconds=1.5` to `2.5`. All other values unchanged. This deliberately adds one second of loss confirmation to trade speed for fewer premature ends. No re-calibration required.
- `test_observation.py`: adjust one existing loss-duration test; four new tests for shaded ball geometry, very dark green rejection, transient miss, and minimum distinct misses. Full suite 144 tests passed locally.
- `README.md`: update observation thresholds and tracking explanation.
- `CHANGELOG.md`: this entry. All other files byte-identical to the base archive. No changes to camera transport, funnel, navigation, servo, search algorithm, sounds, or safety. Physical robot testing remains necessary; prolonged occlusion can still look like a possible shot.


## Stable cue, shadow fallback and extended search confirmation

Base: `ballmate_ball_stability/BallMate.zip` (144 tests). User confirmed improved
calibration after re-recording, but intermittent missed detections in shadow
and during turns, premature cue, and occasional first-frame startup delay.
Authorized scope: improve ball observation/search recognition and startup only.

- `ball_vision.py`: extract contour selection into normal/fallback passes. Normal
  HSV thresholds unchanged; profile-only minimum rotated-rectangle aspect ratio
  (short side / long side) 0.70. If no valid contour remains, try a second mask
  using hue margin 16 (normal 10), saturation/value margin 80 (normal 55),
  minimum V 22 (normal 25), existing absolute hue/saturation bounds, circularity
  >=0.72 (normal 0.68), enclosing-circle fill >=0.66 (normal 0.60), aspect >=0.78.
  If normal candidates are ambiguous, reject instead of broadening. Existing
  morphology (3x3 ellipse), radius, edge rejection, score, ambiguity ratio,
  calibration center constraint, and HSV quantiles remain. Detection metadata
  adds `relaxed` boolean; stored profile format and calibration unchanged.
- `observation.py`: add `Waiting for stable ball` phase and readiness window
  requiring at least 5 distinct frames spanning 0.8 s, at least 4 and >=80%
  detections, latest hit, all hit centers within 8 px and radii within 20% of
  latest. Discard readiness on long frame gap, avoid pre-start frames by existing
  maximum header age, recheck new image before sound call, reset readiness if
  candidate changes before cue. 30 s absolute readiness deadline (including
  repeated attempts before cue), existing 5 s service timeout. Arm disappearance
  detector only after stable ball; preserve detections during sound request;
  60 s observation timer starts after acknowledgment as before. Result status
  available before cue, `cue_sent` false until acknowledgment. Existing
  2.5 s / 8 missing-frame loss rules and final motion tolerances unchanged.
  Shared initial camera recovery helper for observation/search: zero motion,
  one retry after 10 s without valid frame or early process exit, SIGTERM old
  camera process group, wait for exit and no ROS compressed/raw publishers,
  remove old frame/status files, restart. Total startup limit 30 s unchanged;
  show diagnostic counters and elapsed time; no automatic retry during movement
  or in other stages. Initialize recovery flags per tracking operation.
- `ball_search.py`: use shared startup helper with unchanged pose guard and
  search deadline starting at first fresh frame. At scan start record provisional
  pose, then anchor after existing measured stillness check (0.5 s); during
  settling allow existing 0.20 rad yaw bound, after anchor existing 0.10 rad;
  translation bound remains 0.04 m. If any candidate was seen during the
  stationary scan or triggered movement interruption, inspect up to 15 distinct
  frames rather than 5. Rolling last-5 window, existing 3 agreeing hits, center
  spread 12 px, radius fraction 0.20; no frame age or confirmation relaxation.
  Keep normal 5-frame scan if no candidate; update details with frame count.
  Unconfirmed candidate resumes existing scan/route; no direct approach.
  Default sector spacing 30 -> 20 degrees (18 sectors vs 12). Existing radius,
  timeout, safe viewpoint selection, sounds, speeds and coordinate estimate
  unchanged. More sectors can reduce number of relocation cycles within timeout.
- `config.toml`: added `[ball]` fallback_hue_margin=16, fallback_sv_margin=80,
  fallback_min_value=22, tracking_aspect=0.70, fallback_aspect=0.78,
  fallback_circularity=0.72, fallback_fill=0.66; `[observation]` ready_frames=5,
  ready_hits=4, ready_seconds=0.8, ready_center_spread=8.0,
  ready_radius_fraction=0.20, ready_timeout=30.0, ball_camera_retry_after=10.0;
  `[search]` candidate_max_frames=15 and rotation_step=20.0 (was 30.0).
  No other existing config values changed.
- `dashboard.html`: active phase set includes Waiting for stable ball; observation
  text describes new cue order. No existing form, preview or transport change.
- `test_observation.py`: three new tests (dark shifted hue and elongated object,
  no cue until stable ball, bounded startup retry without overlapping publishers);
  adjust two simulation wait limits for the new readiness stage and one old
  shadow baseline assertion to account for new aspect rejection/fallback.
- `test_ball_search.py`: three new tests (late confirmation, moving candidate
  interruption and stationary recheck, isolated candidate does not cause approach).
- `README.md` and this log: document changes and limits.

Local suite 150/150 passed. Latest supplied Dashboard screenshot cropped and
rescaled to 640x480 with the originally reported Profile 1 HSV quantiles
[49,131,40]/[69,231,86]/[74,255,152]: prior detector returned None; new fallback
returned x=346.7, y=323.1, r=47.5 px, circularity=0.777, fill=0.841. The actual
newly recalibrated profile and raw video were not supplied. This is a single
image check, not proof of temporal or field performance. A similarly colored
round object may still be mistaken for a ball. Physical testing required.
Unchanged: camera_worker.py, deployment.py, exploration.py, gate_servo.py,
velocity_guard.py, main.py, robot_monitor.py, start.sh, requirements.txt,
test_ballmate.py, test_deployment.py, test_exploration.py.

## Docking and startup initialization

Base: physically confirmed `ballmate_search_refine` (150 local regression tests).
Scope: independent docking test and return after successful search; no closure,
pickup, delivery, MediaPipe, firmware changes or full automatic mission.

- New `docking.py`: subclass of BallSearch, new active phases, captures the existing
  deployment calibration (reference_robot_pose, push_end_pose, odom_frame, funnel,
  gate and opening angle), invalidates it on new setup/standalone search or sensor
  frame/clock reset. Normal mode requires successful same-session search and valid
  current pose, preserves found ball coordinates. Standalone mode invokes the
  unchanged Deployment.start_deploy and transitions automatically after camera/servo
  cleanup, closing the old velocity guard before spawning the docking guard.
  Reuses deployment folder in standalone; new operation folder otherwise. No reuse
  of old video frames: removes frame.bin and camera_status.json before launch;
  existing bounded camera retry reused. Virtual gate envelope overlaid only for
  navigation; previous gate-envelope cells reset to unknown in raw map and fresh
  LiDAR must establish occupancy. Ordinary route: direct or one checked intermediate
  point; candidates around start, goal and midpoint at .25/.40/.60 m and 8 headings,
  shortest feasible first, one candidate per tick. Standalone side move .25 m left
  or right if clear; no real-user point assumed only in confirmed empty test mode.
  Rotation and straight-line checks use the existing LocalGrid body, map and scan
  freshness; user exclusion kept for normal mode. Docking alone permits signed
  shortest in-place turns; proportional .8, bounded speed; at most two settling
  corrections per turn; progress and heading checked, no forward motion if unsafe.
  Funnel uses unchanged ROS camera mode, no ball detection. After stop waits for
  stationary odometry and post-stop images (existing 1.0 s camera header age + .1 s),
  discards samples if pose moves >8 mm or .025 rad; 3 consistent of 5 distinct
  frames, compares measured x/y, radius and cyclic hue against saved reference.
  Up to two small visual yaw corrections using approximate configured FOV, only if
  y/scale/hue agree. No movement on persistent position/scale/color mismatch.
  Initial approach needs fresh camera and detected funnel for first .10 m; afterwards
  fresh video still required, as close funnel can clip. Longitudinal target is saved
  push_end_pose (allow .15 m to configured reverse distance + .08 m), monitored drift,
  odometry progress, current map, user gap, limited lookahead. No occupied/current hit
  cell ignored; unknown cells only allowed in extra clearance inside known gate
  envelope, never in swept body plus side clearance. No forced physical contact.
  Last .06 m invokes existing servo worker with -40 -> -43 degrees (3° toward open),
  same step .8°, interval .08 s, settle .5 s, GPIO/pulse limits/lease unchanged;
  no closure, no physical feedback. Errors stop wheel commands and detach PWM;
  no automatic retry after contact. Saves docking.json on completed movement,
  mechanical_verified=false and preserves ball estimate for later pickup.
- `velocity_guard.py`: former unconditional v=0,w<0 rejection now rejects unless
  allow_right_turn=True; only docking guard supplies this flag. Speed bounds,
  no reverse for docking, timestamp/lease/EOF/zero burst unchanged; prior modes
  retain their exact left-only in-place behavior.
- `main.py`: new confirmed dock action and readiness validation, active-phase check,
  packaged remote source/config, preview routing, one-shot startup servo opt-in
  prompt (default no, yes arms until ready), existing servo_init action with current
  config angle; cancellation/manual action/disconnect disarms, no automatic reconnect
  initialization. No SSH, ROS heartbeat, sensor, clock or camera parameters changed.
- `robot_monitor.py`: constructs Docking instead of BallSearch; dispatches dock
  command; rejected dock commands preserve existing search result, and active
  failures use stop/cleanup. Previous dispatch branches unchanged.
- `dashboard.html`: new standalone/normal docking card, controls and confirmation,
  active phases/Stop handling, previews, saved pose, x/y errors, radius ratio, hue
  difference, match, distance, commanded servo angle, manual engagement warning;
  standalone uses existing deployment numeric inputs. No earlier field defaults changed.
- `config.toml`: appended `[docking]` only. Exact values below; all other sections unchanged.
[docking]
# Initial floor test: no person in the travel area, gates fitted only after servo init.
side_distance = 0.25
travel_speed = 0.06
turn_speed = 0.25
min_turn_speed = 0.08
position_tolerance = 0.025
angle_tolerance = 0.035
reference_frames = 5
reference_hits = 3
center_spread = 8.0
radius_spread = 0.15
pixel_tolerance = 12.0
hue_tolerance = 15.0
radius_tolerance = 0.15
reference_timeout = 20.0
max_visual_corrections = 2
max_visual_yaw = 0.0873
visual_turn_tolerance = 0.012
insertion_lateral = 0.025
insertion_heading = 0.0873
approach_speed = 0.03
insert_speed = 0.015
insertion_tolerance = 0.005
visible_approach = 0.10
servo_start_remaining = 0.06
# -40 -> -43 degrees; open assist only. Verify mechanical range on hardware.
servo_extra_open = 3.0
timeout = 150.0

- `test_docking.py`: deterministic geometry, visual mismatch/duplicates/hue, raw
  occupancy, direct return, standalone handoff/side/return, yaw correction,
  obstruction, sensor loss, saved ball and one-shot startup/API tests. No hardware.
- `README.md` and `CHANGELOG.md`: documented operation, parameters and limitations.
- Unchanged: ball_search.py, ball_vision.py, camera_worker.py, deployment.py,
  exploration.py, observation.py, gate_servo.py, requirements.txt, start.sh,
  test_ball_search.py, test_ballmate.py, test_deployment.py, test_exploration.py,
  test_observation.py.

Validation: 168/168 unittest tests passed (150 regression + 18 new); dashboard JavaScript syntax checked with Node; Python compiled; remote compressed SSH command 74307 bytes. Physical hardware not tested.

## 2026-12-13 — startup initialization and standalone docking recovery

Base: uploaded `BallMate (5)(1).zip` (23 files). Prior physical results reported
by the operator: deployment +22° → -40°, 40 cm reverse and funnel calibration,
ball profile calibration, observation and successful ball search with sound 1.
The prior independent docking test failed on side-position selection and the
operator had to reconnect after Stop. No successful physical docking claimed.

### Changes (all modified files)

- `main.py`: State.auto_servo_armed default False → True. main() no longer asks
  the HS-81 y/N question; prints a noninteractive clear-mechanism warning. The
  existing try_auto_servo / servo_init request uses deployment.servo_closed from
  config (22° in the supplied file). Automatic init no longer writes the same
  angle back to disk; manual init still saves the chosen angle. No changes to
  stationary checks, GPIO, servo lease, SSH, heartbeat or cancellation protocol.
  Stop/manual action/connection reset still disarm auto initialization; no rearm
  on reconnect. A rejected or interrupted initialization needs manual recovery.
  request_motion('dock') accepts an explicit standalone retry (empty deployment
  object) only when dock_retry_ready is true, bypassing deploy_ready and placement
  settings validation for this case only; preserves displayed map during retry.
  A new placement still requires initialized servo and normal settings validation.
- `deployment.py`: finish() previously always left the angle cleared after a
  deployment started. Now a stopped active deployment with gate_touched=False
  restores dcfg.servo_closed, because no gate motion/alignment has started. Once
  gate_touched=True the initial angle remains unknown; status explains detaching
  gates and manual HS-81 initialization in Connection. Successful deployment,
  movement, servo worker and camera/calibration algorithms unchanged.
- `docking.py`: __init__ adds dock_retry=None; receive invalidates it with saved
  dock memory on frame or backwards-clock reset (existing >1 s threshold).
  Successful start/start_servo/start_deploy/start_ball/start_observe/start_search
  invalidate retry context. New retry_dock_ready(p) requires stopped standalone
  docking, matching gate and odometry frame, and current position within existing
  0.025 m and heading within 0.10 rad of saved stopped pose. status publishes
  dock_retry_ready only when ready; explains invalid pose/context. start_docking
  accepts explicit empty deployment object for retry only, rechecks context,
  camera and servo ownership and reuses gate reference/map without redeployment.
  begin_docking creates new operation cache directory before changing state,
  copies existing map, clears gate envelope to unknown, resets map timestamp and
  waits for fresh transformed scans as before. Initializes dock_side_wait and
  dock_side_scan. finish() previously deleted dock_memory for every error. Now
  standalone pre-approach Stop/failure retains grid, pose and stage when sensors
  are fresh, saved reference exists, gate assist not started, matching odom frame
  and pose is within existing 0.025 m / 0.10 rad of last measured pose. Side stage
  resumes if still within 1.5 × position_tolerance (0.0375 m by default) of ref;
  otherwise retry returns directly to reference. During/after approach, unknown
  pose, stale sensors or invalid frame, no retry context is created; manual servo
  setup required. Existing guard stop/EOF and camera/servo cleanup retained;
  clears temporary dock route, candidate list, wait timestamps and visual sample
  buffers, restores previous motion config. No auto contact retry.
  plan_dock(side): 2 candidates (±90°, 0.25 m) → 48 combinations, one per tick.
  Relative to reference heading: 90,-90,120,-120,60,-60,150,-150,30,-30,180,0°;
  distance factors 1,0.8,0.6,0.4 × side_distance (0.25/0.20/0.15/0.10 m).
  Requires current, candidate and reference turning clearance and clear outward
  and return legs, with virtual gate and original occupied/unknown checks. After
  first exhausted pass, remain stationary and allow fresh map scans to trigger
  new passes during existing sensor_recovery_timeout=15 s; then stop this stage
  if no confirmed route. Existing total docking timeout=150 s and all safety
  checks remain. No changed visual match, insertion or servo-assist parameters.
- `robot_monitor.py`: rejected inactive docking request retains prior test flag
  and result when retry context exists instead of wiping them. mission_status
  gates dock_retry_ready by existing remote readiness, heartbeat and sensor
  publisher checks. Existing cancel acknowledgment, monitoring and Bringup remain.
- `dashboard.html`: standalone text now explains 10–25 cm alternatives and saved
  retry. Confirmation distinguishes new closed-gate setup from retained setup
  (robot and gates not moved manually). Adds dockRetryReady state, checks it in
  buttons(), sends empty deployment settings on retry, shows Retry saved docking
  label for standalone retry, clears readiness on unavailable live status. Same
  Stop action and manual servo controls, no other stage UI changes.
- `README.md`: documents automatic startup, safe setup before launch, recovery,
  side choices, retained reference, limits, separate docking stage; corrects old
  contradictory statements about automatic startup and docking availability.
- `test_docking.py`: adds nine tests for alternate headings/shorter distance,
  waiting for new scans, bounded blocked-map failure followed by full simulated
  retry without redeployment, Stop during side motion, invalid pose/frame,
  no retry after approach, early vs late deployment Stop, cancel acknowledgment
  and manual recovery via State, and configured automatic servo angle without
  rewriting config. Existing tests unchanged.
- `CHANGELOG.md`: this entry. No other files modified or added to the archive.

### Parameters and validation

`config.toml` is byte-identical. No added/removed configuration keys. New internal
side heading list and distance factors specified above. Existing 15 s recovery,
0.10 s control interval, 0.025 m pose / 0.10 rad heading limits, 150 s mission
limit, 0.06 m/s travel, 0.25 rad/s turn, +22/-40/-43° commands and all clearance,
HSV, camera, ROS, GPIO and SSH values unchanged. -43° remains experimental.

Original archive: 168 tests passed. Updated source: 177 tests passed
(`python -m unittest discover -q`, 9 additional). Dashboard JavaScript syntax
(`node --check`), shell syntax (`bash -n start.sh`) and Python compileall passed.
Tests use mocks, synthetic images and simulated odometry, not a live ROS robot.
No physical validation of automatic startup, retry or docking in this release.
No pickup, delivery, MediaPipe, firmware change or Full mission added.
No ball_profiles.json was present in the uploaded archive; the live local
profile file must be retained when installing. It is not generated or replaced.


## 2026-12-13 — Direction-based docking, camera off for approach

Base: previous 177-test BallMate archive. Operator reported on hardware that the
previous flow worked until `Funnel reference not confirmed; no insertion attempted`.
No new physical test has been performed for this revision.

- `docking.py`: `visual_match()` unchanged (3/5 distinct consistent detections,
  center spread 8 px, radius spread 15%, hue comparison and old strict `matched`
  diagnostic). Added `visual_heading()`: estimate yaw by `-atan2(dx, fx)` using
  the existing camera FOV and the saved off-center X. Reject hue difference >15
  or proposed correction magnitude >0.0873 rad; combine with bearing to the stored
  insertion target. Clamp to intersection of lateral corridor (0.025 m, reserving
  the existing 0.012 rad turn tolerance), stored insertion heading tolerance
  (0.0873 rad) and max correction relative to reference (0.0873 rad). Reject an
  empty intersection or a clamped heading differing from visual aim by more than
  0.0873 rad. Minimum insertion distance 0.15 m remains unchanged.
- `Docking.tick_docking()`: Y offset and radius ratio no longer gate approach or
  yaw correction. X tolerance 12 px is a correction trigger, not a mandatory exact
  match. Up to two stationary visual corrections, then accept a usable direction
  within the existing saved-pose corridor; no unconfirmed approach. Record
  `visual.direction_confirmed` and `visual.approach_heading`; `visual.matched`
  remains an exact-match diagnostic. Camera process/frames checked only during
  stationary visual confirmation. On acceptance call existing `close_hardware()`
  (before any docking servo command), clear preview frame and begin odometry-based
  straight approach. Remove mandatory fresh camera and funnel visibility checks
  during approach and insertion settling. Update status messages. Keep existing
  camera shutdown/cleanup, LiDAR/unknown cells, odometry, guard, heartbeat, drift,
  progress, user clearance, distance limits and no-contact-retry checks unchanged.
- `config.toml`: removed obsolete `docking.visible_approach = 0.10` (previously
  required funnel visibility for first 10 cm). No new keys or changed values.
  `radius_tolerance=0.15` now affects only the strict-match diagnostic;
  `pixel_tolerance=12.0` affects that diagnostic and yaw correction trigger.
  All speeds, distances, servo angles and camera settings unchanged.
- `dashboard.html`: docking description and direction status only; show
  `Confirmed; camera off` instead of requiring `Matched`; retain X/Y/radius/hue
  metrics. Retry, Stop and all other UI controls unchanged.
- `test_docking.py`: extend simulated camera inputs and count reads while off;
  four new tests for Y/radius discrepancy with correction, no frames needed after
  camera shutdown, missing/wrong-hue funnel rejection, and bounded heading.
  All existing tests retained.
- `README.md`: document the direction-only camera use and approximate docking.
- `CHANGELOG.md`: this entry only.

Verification: 31 docking tests and full suite of 181 tests passed (177 existing +
4 new), using synthetic frames and simulated odometry, not ROS hardware. Mechanical
engagement remains unverified; wrong red/orange objects and camera extrinsic/odometry
errors can still cause misalignment. Stop at unexpected contact; keep the test area
clear and physical power-off available. No new automatic insertion retries, gate
closure, collection, MediaPipe or full mission. All other 17 files byte-identical
with previous archive; no ball profile supplied in base archive.

## 2026-12-13 — Slow distance-linked docking assist and startup recovery

Base: the 181-test direction-docking archive. Operator reported physical trials:
intermittent early straight-gate drift after about 1 cm, possible left-wheel
nonrotation, one missing-video startup, and a later successful deployment/return
but a missed mechanical insertion slightly to the right. The old short servo
assist moved only once visibly. Wheel fault and actual contact force were not
measured. This revision is not yet physically tested.

- `config.toml` (`[docking]`): add `left_bias_deg = 1.5` and
  `slow_approach_distance = 0.16`; change `servo_start_remaining` 0.06 -> 0.08 m
  and `servo_extra_open` 3.0 -> 4.0 degrees (target -43 -> -44 with default
  opening angle -40). No other keys or values changed or removed. Verify actual
  linkage range detached before use; software limits -45/+45 remain unchanged.
- `docking.py`, `visual_heading()`: preserve raw hue/yaw and corridor validity
  checks; aim toward saved X plus `fx*tan(1.5 degrees)` (positive left yaw).
  Clamp the requested bias to the existing corridor, never widen it. A bias
  may be partly or entirely clipped if the robot is already near its left edge.
  `tick_docking()` requests correction whenever the clamped target differs by
  more than existing 0.012 rad; `pixel_tolerance=12` now diagnostic only, not
  a correction trigger. Existing max two corrections and 0.0873 rad yaw limits
  remain. Record requested `visual.left_bias_deg` and existing actual heading.
- `Docking.begin_docking()` adds `dock_servo_begin` and `dock_servo_fraction`.
  `tick_docking()` slows from the existing 0.03 m/s to 0.015 m/s for the final
  16 cm (previously 6 cm), leaves the opening command at -40 for the first 8 cm
  of that segment, and starts one servo worker on the final 8 cm. Existing
  near-end speed formula min(speed, max(0.01, remain*0.8)) unchanged. The worker
  receives nondecreasing progress fraction from the measured travel since it
  started, normalized by the remaining distance minus the existing 5 mm stop
  tolerance. With five 0.8-degree increments over about 7.5 cm, each increment
  is released after roughly 1.5 cm, not after a fixed time. `dock_servo_tick()`
  sends timestamp and fraction, and the settling phase sends 1 only after the
  odometry stop threshold has been reached. Record `servo_ramp_progress` as
  requested ramp progress (not actual mechanical feedback). No extra motion
  beyond the saved target; no deliberate pushing against blocked cells, no
  blind 10–20 cm overtravel, no automatic contact retry. Actual contact distance
  depends on gate geometry. Camera remains off during approach. Existing
  progress stall timeout 3 s, drift, map/scan/odom/SSH, user clearance and final
  pose checks remain unchanged; no sensor exceptions added.
- `gate_servo.py`, `run()`: optional internal `servo_progress_ramp` mode only
  for docking. Normal initialization and deployment keep their one-field
  timestamp protocol and time ramp. Docking uses two fields, timestamp and
  fraction in [0,1], accepts only fresh nondecreasing timestamp and monotonic
  fraction; malformed/out-of-range values fail. Each ramp index is allowed only
  once the corresponding fraction is reached. Minimum step interval 0.08 s,
  step 0.8 degrees, settle 0.5 s, lease 0.8 s, pulse widths, GPIO and detach
  on EOF/timeout/stop are unchanged. No repeated reversals or closure; actual
  angle remains unmeasured. The final small step may settle after wheel stop.
- `deployment.py`, `start_linear()` / `linear_tick()`: preserve original
  measured start pose, limits (lateral 0.025 m, yaw 0.10 rad, negative travel
  -0.01 m) and speed. Add `drift_since` and `drift_rechecked` per linear leg.
  On a first drift violation in the first 0–2 cm, command zero and wait for
  stationary odometry (existing 0.5 s criterion), at most 2 s, with original
  drift limits. Resume only if measurements return within limits; never reset
  the origin. Persistent, repeated or later violation stops the stage with
  phase, travel in cm, lateral offset in cm and yaw in degrees. This is not a
  repair of a failing wheel; inspect hardware before further tests.
- `deployment.py`, `_tick()`: on camera start reset two internal retry flags;
  if worker exits or no fresh frame after 10 s, close existing worker once,
  wait for its exit and ROS publishers to disappear, clear old frame/status
  files, relaunch while stationary. Existing total camera startup timeout 30 s
  remains, no duplicate processes; later reversing/calibration rules unchanged.
  This addresses deployment startup only; docking/observation/search already
  have their own startup retry. Camera acquisition settings unchanged.
- `dashboard.html`: label servo value as target and display requested ramp
  progress (odometry) as a percentage; other controls and status handling unchanged.
- `test_docking.py`: adjust expected servo target -44 and synthetic camera X
  to follow yaw even with zero artificial bias; two existing visual test biases
  30 -> 42 px to still exercise correction. Fake worker waits for progress and
  captures fractions. Add two tests: bounded left aim/two slow halves/target
  limit, and stalled travel does not advance servo before safe stop.
- `test_deployment.py`: simulated publisher count support; add five tests for
  stationary one-time camera retry, bounded missing video, transient and
  persistent early drift, and actual servo worker logic with mocked GPIO and
  time for five travel-linked increments. No old tests removed.
- `README.md`: update operation and recovery instructions. `CHANGELOG.md`: this entry.

Verification: full suite 188/188 passed (181 previous scenarios retained, 7 new;
21.097 s). Synthetic odometry, fake GPIO and synthetic camera only; no hardware
or force verification. Remaining files byte-identical to the 181-test archive.
Keep any local ball_profiles.json (not supplied in this archive).


## 2026-12-13 — Later slowdown and bounded standalone insertion extension

Physical report (user, previous build): approach worked but the robot slowed
while still roughly 10 cm away and stopped at first funnel contact. Mechanical
engagement was not achieved. No measured contact pose or force data available.

- `config.toml`: `slow_approach_distance` 0.16 -> 0.08 m;
  `servo_start_remaining` 0.08 -> 0.04 m; new `standalone_insertion_extra` =
  0.03 m. No deleted keys. Speeds, left bias, servo endpoints and safety limits unchanged.
- `docking.py`: validate extension in [0, 0.03] m at construction and start;
  `begin_docking` offsets the standalone target along saved placement yaw, not
  the funnel image center. Normal docking uses zero extension. The original
  calibration is unchanged; diagnostics retain `placement_target`, updated
  `insertion_target`, and `insertion_extra`. `tick_docking` uses the extended
  length for the existing alignment length upper bound (only +3 cm for standalone),
  approach progress, servo schedule and final pose check. Final pose error message
  now refers to the planned target. Camera, live map/obstacle checks, safety
  corridor limits, stop, progress watchdog and no automatic contact retry unchanged.
- `test_docking.py`: adjust the existing two-half test to 4 cm + 4 cm and
  3 cm target extension; add two tests for standalone-only bounded extension,
  late slowdown and stopping on live obstacles in the extended segment.
- `README.md`: describe the new distances and experimental limitation.
- `CHANGELOG.md`: record physical report, changes, tests and limitations.

The extension does not guarantee 3 cm of actual movement after physical contact.
No force sensor or mechanical verification is available. Stop on resistance or
misalignment. Test with no person in the travel area.

Verification: 190/190 automated tests passed (22.341 s), including 35 docking
tests (8.200 s). Two new tests and the adapted existing test passed. No physical
test of this build. Keep local ball_profiles.json if present.

## Independent retrieval floor test (after successful physical docking)

**Physical report, previous contact_docking archive:** operator reported "10/10", gates seated perfectly. No change to the tested docking, search, deployment, servo, camera or velocity guard algorithms; all existing numeric configuration keys unchanged. The following new test has not yet been physically exercised.

- **retrieval.py (new):** `Retrieval(Docking)` orchestrates independent deployment -> search -> return docking -> operator confirmation -> loaded approach -> operator confirmation -> close and return. It records the actual initial robot pose, original commanded closed angle, ball profile and odometry frame. On successful deployment it rebases the map by integer cells around a virtual point 0.25 m ahead of the original pose (same resolution, occupancy preserved), creates search context with the saved gate, and calls the existing non-manual search. It uses the existing configured search settings, not edits in the search form. After search it retains the ball estimate and uses `begin_docking` with `dock_test=True`, `dock_stage='return'`, keeping the verified standalone 0.03 m extension and bypassing the artificial side leg. Transitions wait for stopped camera and servo, clean guard exit, exclusive velocity graph, fresh sensors, stationary pose within existing 0.025 m/0.10 rad tolerance; existing startup and link timeouts apply. New operation IDs for automatic transitions. No search/dock if prior stage failed or ball not found.
- **retrieval.py:** `capture_heading` compensates the lateral gate offset by `asin(left/range)`; `capture_pose` transforms the forward/left offset into odometry. `start_collect`, `begin_loaded`, `loaded_turn`, `loaded_leg`, `loaded_arrival`, `tick_retrieval`: require completed docking and operator confirmation; measured full front extent 0.20–0.45 m, maximum half-width 0.20–0.40 m (also at least existing configured bounds). Rear remains existing configured extent. Use larger footprint for map and collision checks without clearing real hits or unknown cells. Route first to a visually useful standoff, rotate with limited angular speed and ramp, then stationary re-detection using existing three-of-five search confirmation and camera restart routine. The fresh estimate must agree with saved estimate within 0.15 m. Stop camera before final approach; target the displaced gate center; limit final travel to 0.40 m. No motion if turn/leg not clear or coverage insufficient. Position tolerance 0.015 m, heading tolerance 0.025 rad, settled pose up to 1.5x tolerance. Startup motion limit 0.01 m/0.035 rad; measurement/closure motion limits 0.008 m/0.025 rad; straight drift stops above 0.02 m/0.07 rad or overshoot. Progress refreshed at 0.002 m/0.003 rad increments, existing 3 s progress timeout, 0.08 m configured odometry jump limit and 0.25 rad jump limit, existing fresh scan/odom and link checks. Angular target proportional gain 0.7, minimum 0.06 rad/s; linear target gain 0.6, minimum 0.01 m/s. Direct checked paths only. Stop at obstruction, no changes to existing guards, no LiDAR exceptions. Stage result status reports home, saved ball, pickup pose; map shows ball without stale virtual gate overlay in loaded travel. New loaded guard allows both turning directions with lower speed bounds, uses same guard source and lease.
- **retrieval.py:** `start_deliver` requires stationary valid pickup context and operator confirmation of ball inside gates; commands existing servo worker from final docking angle (-44 degrees by default) to stored initial closed angle (+22 by default), while zero wheel velocity. No change to step (0.8 degrees), interval (0.08 s), PWM limits/lease or settle time. After successful command, return to original robot position with the larger footprint and same speed limits; no user/leg detection, no mechanical verification, no extra contact pressure. `finish`, `abort`, `receive`, `status` and independent start wrappers invalidate stale context after Stop, sensor frame/time reset, changed pose or other operations, restore temporary travel config, and expose confirmation readiness. No automatic contact retry or actual-person delivery.
- **config.toml:** new `[retrieval]` only: `gate_forward=0.10`, `gate_left=0.05`, `visual_standoff=0.40`, `speed=0.04`, `pickup_speed=0.025`, `turn_speed=0.15`, `min_turn_speed=0.06`, `turn_acceleration=0.30`, `linear_acceleration=0.04`, `position_tolerance=0.015`, `angle_tolerance=0.025`, `visual_timeout=30.0`, `max_ball_shift=0.15`, `max_pickup_travel=0.40`, `timeout=180.0`. Distances in m, linear speeds m/s, angular speed rad/s and accelerations per second. All old keys/values unchanged.
- **main.py:** imports Retrieval, expands active-phase and cancellation checks, validates new `retrieve`, `collect`, `deliver` requests, uses selected saved search profile and existing deployment settings, passes measured envelope and new config to remote source, embeds retrieval source, permits retrieval preview and new confirmed HTTP actions. No changes to SSH, heartbeat, profile saving or existing requests.
- **robot_monitor.py:** constructs Retrieval instead of Docking, dispatches three new commands, reports/clears rejected retrieval context and combines continuation readiness with existing sensor/connection readiness. No change to ROS or sensor monitoring.
- **dashboard.html:** separate experimental card with measured open envelope, three explicitly confirmed start buttons, Stop, stage status, ball/target/start coordinates, preview canvas; extends active phases, button guards, API dispatch, status and camera route to new stage. Existing step cards unchanged. Existing Full mission remains disabled.
- **test_retrieval.py (new):** 10 hardware-free tests: offset transform, map rebase, simulated loaded approach/closure/return, obstacle stop, stale-sensor stop, required valid pickup context, disagreement of fresh ball estimate, deployment-to-search transition, search-to-dock transition preserving 3 cm extension, cancel pending continuation. All 190 previous tests unchanged and passed; total 200 passed. New test not physically verified; no actual GPIO/ROS/hardware exercised by these simulations. No integrated physical outcome claimed.
- **README.md / CHANGELOG.md:** instructions and explicit limitations, physical report and complete new-stage change record.

## Retrieval: partial gate closure and measured width (2026-12-14)

- Operator reported preceding standalone docking seated the gates perfectly (10/10). In the new retrieval UI, 0.06 m half-width was invalid and the card stayed Idle. Screenshots do not show an additional runtime error. No further physical retrieval result established.
- `dashboard.html`, `main.py`, `retrieval.py`: lower accepted half-width from 0.20 to 0.05 m (maximum 0.40 m unchanged), including both server and robot validation. Front remains 0.20–0.45 m with configured floor; loaded collision envelope still takes max(configured robot extent, measured open extent), so default half-width never below 0.09 m. No clearance, guard or LiDAR change. Measured width is maximum lateral extent from axle, not half of rear wall alone.
- `config.toml`: add `[retrieval].travel_close_deg = 15.0`; no previous values removed or changed. Current deployment opens continuously +22 to −40 in 0.8-degree steps, not three fixed angles. Travel target is experimental, not a verified 90-degree arm angle.
- `retrieval.py`: `start_collect` checks servo ownership, derives travel angle towards stored closed angle from completed docking command, validates servo limits and partial opening, updates existing servo endpoints. `tick_retrieval` adds `Partially closing gates` after guard startup and before loaded movement; commands zero wheel velocity, uses existing stationary and pose checks, servo lease and hardware worker, and continues only after successful exit. Saves `travel_angle` only on success. Failure stops stage and invalidates continuation. `start_deliver` closes from saved travel angle, not docking angle. Default −44 → −29 → +22 degrees. Existing stationary thresholds and servo step/interval/settle unchanged. No change to pickup geometry (approximate; physically verify with partially closed gates), speeds, docking or placement. Add missing explicit `json` import for standalone guard launch; combined remote script previously also imports json through other modules, so not an established hardware failure.
- `dashboard.html`: rename collect button, update confirmation and footprint hint, add partial-closure phase to busy list; keep existing confirmation/Stop workflow.
- `test_retrieval.py`: update existing integrated travel and failure tests to expect partial closure but no full capture closure on blocked/mismatching paths; add five tests for 6 cm validation, conservative footprint, stationary sequence, servo failure and standalone guard serialization. All 205 tests passed (200 previous + 5 new, 25.139 s). No physical test of new closure.
- `README.md`: update input, partial closure and final closure instructions. No changes to previous docking, deployment, search, camera or servo worker.

## Fixed retrieval geometry and empty-floor search clearance

- Operator report: integrated retrieval stopped during Search & locate ball with `Clearance recovery timed out: Turning clearance or LiDAR coverage unavailable`. The exact physical cause is not established without the saved map/scan. Found a software issue: the synthetic map origin was treated as a person in the empty-floor search.
- `exploration.py`: `LocalGrid.has_user` defaults to True. `rotation_safe`, `safe` and `arc_safe` skip only the person-distance term when explicitly false; boundary, occupied/unknown cells, live hits, footprint, and clearance remain unchanged.
- `retrieval.py`: deployment-to-search context now explicitly sets `floor_test=True`; the ordinary search keeps person protection. `start_retrieval` reads fixed geometry from `retrieval` config rather than the incoming request; the inner length is validated and recorded in config. `begin_loaded` uses max(robot half-width, gate half-width + absolute gate-left offset), i.e. 0.11 m rather than 0.09 m for the supplied 0.06 m gate half-width. The 0.10 m capture center forward and 0.05 m left remain unchanged: the inner arm length alone cannot establish the axle-to-gate center distance.
- `ball_search.py`: new grid copies the floor-test designation from the internal context only. On that empty-floor test, the initial saved-gate view can be checked without turning if within the camera FOV less half a scan step (default 20 degrees); an already-aligned stationary scan also needs no turn. This branch issues only zero velocity and clears obsolete clearance-wait bookkeeping. Actual turns still require the same swept-disc and live LiDAR coverage checks, and the existing 15 s recovery with clear-scan confirmation; diagnostics distinguish occupied cells, unknown cells, coverage and map boundary. Ordinary search parameters, detector and motion control unchanged.
- `config.toml`: added `[retrieval]` keys `front_extent=0.30`, `gate_half_width=0.06`, `gate_inner_length=0.10` (m); no existing keys or values changed. Dimensions must cover the real partially open assembly, including protrusions.
- `main.py`: retrieval HTTP command accepts only saved profile slot and deployment settings; dimensions no longer submitted by the browser. `dashboard.html`: removed the two editable dimensions, their validators, listeners and payload values; retained setup confirmation and instructions.
- `test_ball_search.py`: two new tests for stationary initial view with missing rotational coverage and actual turn blocked by insufficient coverage. `test_retrieval.py`: one new grid test for synthetic person versus occupied/unknown cells; updated three assertions/scenarios for config-only dimensions, offset-aware half-width, and floor-test context. `README.md`: updated setup and search documentation.
- Verification: 208 unittest cases passed (205 previous, 3 new); physical retest pending. No changes to docking, deployment, servo, camera, velocity guard, observation, ball detector, speeds, or docking +3 cm extension. The geometry numbers are operator estimates; verify the whole swept envelope before operating. No bypass of real LiDAR obstacles and no automatic blind retreat added.


## Retrieval docking and loaded-turn recovery — 2026-12-14

Base: `fixed_geometry_retrieval/BallMate.zip` (208 tests). Operator reports deployment camera rejected all frames (191 received, 0 accepted, header age about 1.062 s), a program restart helped; retrieval docking slowed too early and needs slightly more insertion travel, and the next loaded stage stopped with `Open-gate turn clearance unavailable; no movement.` Earlier ordinary standalone docking was physically reported 10/10; the new changes have not yet been hardware tested. The exact reason for the loaded-turn block is unverified.

- `config.toml`: add `[retrieval].docking_slow_distance = 0.06` and `docking_insertion_extra = 0.04` (m); no existing values removed or changed. Ordinary standalone remains 0.08 m slow zone and +0.03 m extension; normal non-test docking extension remains zero.
- `docking.py`: `begin_docking` accepts an optional, bounded retrieval-only profile (extension 0.03–0.04 m; slow distance between existing 0.04 m servo ramp and 0.08 m). Save effective `dock_slow_distance` and `slow_approach_distance` in diagnostics. `tick_docking` uses it for the slowdown condition and speed selection. Existing final 0.04 m servo ramp, 0.005 m stopping tolerance, speeds 0.03/0.015 m/s, angle −44°, left bias 1.5°, drift, corridor, sensor and progress checks unchanged. The extra centimeter is a commanded travel limit, not a contact sensor or force target.
- `retrieval.py`: validate the two new settings before deployment, pass the profile only at the search-to-dock transition. `begin_loaded` explicitly keeps `has_user=False`. `loaded_turn_blocked` checks the blocked cells of the former full rotation disc against the union of oriented padded footprints on the commanded shortest sector: samples at most 5 degrees apart, padding bounds corner travel between samples; includes angular allowance at each end (turn speed × velocity lease, default 0.0525 rad). No occupied or unknown swept cell is declared free. `loaded_turn` resets the recovery state. `tick_retrieval` skips clearance for a turn already within the existing 0.025 rad tolerance; for actual rotation it checks the swept sector and unchanged full LiDAR coverage/map boundary, reports occupied/unknown counts, stops and waits at most 15 s, resets the angular command and progress timer, resumes only after 3 distinct fresh clear scans. Other loaded motion and geometry unchanged.
- `deployment.py`: add `deploy_camera_age_retry` and `deploy_camera_attempt_at`. First retry at 10 s or driver exit unchanged. If second worker stays alive and reports header_age after 7 s, with at least 8 s remaining, stop that worker, wait for publishers to disappear, delete stale preview and start a third worker at min(current FPS, 10). 30 s total startup deadline, 1 s header and receipt limits, and 5 FPS preview unchanged; base 15 FPS unchanged. No new dependencies or ROS driver changes. Camera remains stopped from robot motion until a fresh frame arrives.
- `test_retrieval.py`: update existing handoff test to check the separate profile and unchanged standalone settings; add swept-sector, transient recovery and missing coverage tests. `test_docking.py`: optional profile for simulator and new later slowdown/extra-centimeter scenario. `test_deployment.py`: add delayed-camera recovery and bounded third launch tests.
- `README.md`: document all three changes and experimental limits.

No changes to SSH, hardware driver, camera worker, servo worker, detector, search, occupancy-map integration, independent velocity guard, dashboard, or previously saved profiles. No live ROS/GPIO or physical test in this environment.

Validation: `python -m unittest discover -q` — 214 tests passed (25.871 s), including 6 new tests. Python compilation and Bash syntax checks passed.


## Global obstacle clearance tuning — 2026-12-14

Base: `retrieval_turn_recovery/BallMate.zip` (214 tests). Operator reported seven occupied cells during loaded turn, zero unknown cells, valid LiDAR and map boundary not reached; a bed is ahead and the operator reports substantial separation. The exact locations of the seven cells have not been measured. Operator requested a threefold reduction of the global forward collision margin.

- `config.toml`: `[exploration].clearance` 0.12 → 0.04 m; `[exploration.limits].clearance` lower bound 0.12 → 0.04 m, upper bound remains 0.40 m. Add `person_min_combined_clearance = 0.42` m to preserve the previous human-distance exclusion; `person_clearance` remains 0.30 m. All physical extents, speeds, timeouts, angles, and other configuration remain unchanged. The existing `min(clearance, side_clearance)` calculations now give 0.04 instead of 0.05 m; direct docking side margin stays 0.05 m.
- `exploration.py`: `LocalGrid.__init__` derives `person_required = max(clearance + person_clearance, person_min_combined_clearance)` (optional key defaults to zero for old configs). `rotation_safe`, `safe`, `arc_safe` and the saved-user separation diagnostic use this combined threshold. At the new default, person exclusion is unchanged from 0.12 + 0.30 m. Empty-floor tests still have no virtual-person exclusion. The collision algorithms, physical dimensions and unknown/live-hit checks themselves are unchanged.
- `test_exploration.py`: keep the historical 0.12 m explicitly in RobustnessTests' geometry fixture and `test_close_start_obstacle_blocks_departure`, so original fixed obstacle coordinates still exercise their original margins. `test_start_waits_for_blocked_or_unknown_cells_without_motion` places its unknown cell at x=0.22 instead of 0.30 m to exercise the new default front margin. Add a default-configuration test for removal of an excessive margin, preservation of occupied/unknown blocking and preservation of combined user separation.
- `test_retrieval.py`: add a new swept-turn test comparing 0.04 and 0.12 m, checking that physical LiDAR hits and unknown cells continue blocking.
- `README.md`: document changed default, effective directional margins, separate human-distance floor and unvalidated physical braking.

The servo angle (−44 to −29), retrieval docking profile, camera recovery, velocity guard and all other algorithms unchanged. No hardware validation. The first 214-test run with the config-only change produced 13 failed assertions (old margin geometry and user-distance expectations); these were not silently discarded. Historical test fixtures and the combined user-distance floor are addressed above.

Validation: `python -m unittest discover -q` — 216 tests passed (25.194 s), including two new tests; Python compileall and Bash syntax passed. No physical validation.


## Near-final full mission integration — 2026-12-14

Base: `clearance_tuning/BallMate.zip`, 216 tests. Operator report: all tested behavior worked, docking was mechanically engaged, but the −29° travel position did not close the arms far enough to approximately 90°. Operator requested an absolute servo angle near 0° and a full sequential mission in the third dashboard tab. This report is not evidence that the newly integrated full chain has been physically validated.

- `config.toml`: replace `[retrieval].travel_close_deg = 15.0` (relative movement, previous −44° to −29°) with `[retrieval].travel_angle = 0.0` (absolute target). Default movement −44° → 0° → +22°. No other configuration keys or values changed. No change to servo step 0.8°, interval 0.08 s, limits, speeds, geometry, 0.04 m obstacle margin or 0.42 m human-distance floor. Existing retrieval docking 0.06 m slow section, +0.04 m insertion, 0.04 m servo ramp and 1.5° left bias unchanged.
- `retrieval.py`: `travel_angle()` validates absolute target strictly between docking and closed endpoints, also within configured servo limits. `start_full()` validates all four stage settings, calibrated profile, servo/camera and fresh sensors; saves `full`, original pose, user point, odom frame, profile, geometry, initial angle and stage settings. Computed placement reserve = loaded bounding radius + combined person gap + deployment push + docking extension (default ~0.830 m); candidate minimum includes 1.5 × pose tolerance (~0.882 m). Reject too-small exploration radius; check actual placement again before deployment. `finish()` chains explore → deploy → observe → search → dock, requires sound cue and possible shot before search and a found ball before docking. `_tick()` waits for idle previous processes, fresh sensors, matching odom and pose; rejects loss of the real user map and never falls back to a standalone deployment. The independent floor test retains the old map rebasing and virtual-person behavior. Full docking uses the saved user with `dock_test=False`. `status()` publishes `full_stage`, `full_active`, `full_user`, `full_delivery`; `full_terminal` records stop/done. `abort()` cancels pending mechanical confirmations as well as active motion. `retrieval_valid()` also verifies real user-map identity on full continuations. `begin_loaded()` retains `has_user=True` for full mission, false for floor test. `tick_retrieval()` retains the previous swept-sector obstacle checks and adds the existing combined user separation to loaded turns and straight legs. `delivery_pose()` chooses a direct checked pose rather than original close starting pose: loaded radius + combined person clearance + 0.05 m, with offsets 0/0.10/0.20 m and bearings 0/±30/±60/±90 degrees. No new configuration keys for these internal limits. Final delivery closes gates and stops without automatic release; the two existing inspection checkpoints remain. Map shows real user for full mission and omits the detached-gate marker after docking.
- `exploration.py`: `choose_space()` filters final placement candidates by optional internal `placement_min_user_distance` only when full mission sets it. Normal independent exploration uses the original selection. No changes to sensor integration or velocity guard.
- `docking.py`: `begin_docking()` permits the existing bounded retrieval profile in a real-user mission (requires a user point); ordinary standalone and ordinary saved docking profiles remain unchanged. Insertion with a real user checks the existing combined person-distance floor along sampled approach, not just the old 0.30 m endpoint threshold. No changes to funnel detection, servo ramp or physical insertion tuning.
- `main.py`: accept `full` with saved profile slot and measured user distance, build validated exploration/deployment/observation/search settings; reject unrelated starts while full context is active; use existing motion endpoint and command transport. Adjust embedded-source import removal for changed retrieval imports. No changes to SSH transport, heartbeat, ROS driver startup, profile persistence or preview pipeline.
- `robot_monitor.py`: dispatch `full` to `start_full()`; report a rejected full start as stopped. Existing Stop and sensor handling retained.
- `dashboard.html`: activate Full mission tab with profile, measured distance, setup confirmation, start/stop, seven-stage progress, status, user/delivery coordinates, shared camera and map, and two confirmation buttons routed to existing collect/deliver commands. Disable unrelated operations while full mission is active. Keep independent Steps and Connection. No new dependency.
- `test_retrieval.py`: update five existing angle expectations −29° → 0° (including capture/delivery, obstacle stop, visual disagreement, stationary partial closure).
- `test_full_mission.py` (new): eleven tests for validated start, rejection of standalone/unsafe angle, mocked successful exploration/deployment/observation/search handoffs through real transition/docking setup, no-shot/no-ball stop, loss of saved user map, Stop while awaiting confirmation, simulated loaded pickup/return with user clearance, person-blocked turn, safe delivery pose, placement reserve, and server command/profile preservation. Existing subsystem tests retained.
- `README.md`: activate third-tab instructions, update angle and physical-test status, describe safe delivery and remaining limitations.

Verification: `python -m unittest discover` — 227 tests passed (216 previous + 11 new; 25.649 s). First integration run revealed two remote-source compilation errors caused by import stripping; fixed and rerun successfully. Python compilation, Dashboard JavaScript syntax, Bash syntax and ZIP integrity checked. No physical test of 0° or full mission. The original archive and the operator-approved baseline remain available. No MediaPipe, actual human tracking, autonomous release or repeated automatic exercise loop.

## Camera brightness control (near-final mission base)

Operator's camera readback showed brightness 50 (factory 128), gain 215–235,
automatic exposure, and severely dark ball imagery. Manual V4L2 brightness 160
was not retained in the observed readback. Set the driver launch parameter
explicitly rather than change the ball detector. Hardware effect still unverified.
The reported SSH heartbeat loss is a separate stop condition and is unchanged.

- `config.toml`: added `[deployment] camera_brightness = 128`; previously the
  driver default was used. No other configuration value changed.
- `camera_worker.py`: `camera_driver_command()` constructs the existing command
  with the added ROS integer parameter `brightness:=<value>`; `run()` uses it.
  Image transport, FPS, format, frame processing and freshness remain unchanged.
- `deployment.py`: added `validate_camera_brightness()` (integer 0–255, bool
  rejected); `launch_camera()` uses the latest saved base brightness even if its
  phase-specific configuration is older (including a 10 FPS retry).
- `main.py`: `State.save_camera_brightness()` validates and persists the setting
  locally via the existing atomic configuration writer, rejects changes while a
  mission is active/stopping or a start is pending, logs saved values; `snapshot()`
  exposes the value; `request_motion()` includes it in every new start message;
  `load_config()` validates it; the existing protected POST handler accepts the
  new non-motion save action. No new motion action, no SSH watchdog changes.
- `robot_monitor.py`: applies the validated value to `mission.deploy_base` after
  start expiry/active checks and before the requested step begins. This keeps
  automatic transitions and future camera launches on the same brightness.
- `dashboard.html`: added Connection → Camera settings, integer field 0–255,
  Save brightness, saved-value/status/error text, and locks during active
  operations or full mission. The setting takes effect at next camera launch,
  not during a live frame stream.
- `test_ballmate.py`: four added checks: default/driver argument, authenticated
  HTTP persistence and next start message, invalid and active-setting rejection,
  current brightness on camera launch including reduced-FPS retry.
- `README.md`, `CHANGELOG.md`: document the new option and restrictions.

All other files and parameters are unchanged. Saved ball profiles are not modified.

## Adaptive ball calibration (after brightness control)

Physical feedback: brightness 128 produces a much clearer green ball, but
calibration intermittently detects it and fails to collect 15 consecutive frames.
The screenshot shows a valid circular detection at 1/15. Cause confirmed in code:
any missed detection previously cleared the entire calibration sample list.

- `config.toml`: added `[ball] calibration_window_frames = 30` and
  `calibration_min_saturation = 45`. Existing numerical settings unchanged.
- `ball_vision.py`, `detect_ball`: initial calibration previously tried only
  S >= 65, V >= 35. Now tries bounded shadow masks S >= 65/V >= 25 and
  S >= 45/V >= 22 if the initial circle is absent or has circularity < 0.80
  or fill < 0.85. Shadow trials use existing fallback circularity 0.72,
  fill 0.66 and aspect 0.78. Ambiguous trials are rejected; if there is an
  existing candidate, alternative centers must be within half the larger
  candidate radius and area*circularity*fill must improve. Stops trying once
  circularity >= 0.80 and fill >= 0.85. Primary calibration and tracking
  ambiguity ratio, hue bounds, morphology and radii are unchanged. Tracking
  saturation floor 65 is lowered only when the saved profile's measured
  lower S is below 65, with hard floor 45. Tracking V floors remain 25/22.
- `ball_vision.py`, `summarize_ball`: aggregate per-frame low/high HSV percentiles
  with lower/upper 10%/90% order statistics (floor/ceil indices), instead of
  their medians; median HSV and geometry aggregation unchanged. Profile schema
  unchanged, previous saved profiles remain valid.
- `observation.py`, `tick_ball`: keep up to 30 distinct fresh frame metadata,
  including misses; require 15 hits consistent with latest detected center
  (5 px) and radius (18%), then existing median stability check. Only a valid
  current frame can finish calibration. Nonstationarity or inter-frame gap
  greater than 1 s clears the window. Timeout stays 30 s; pose, odometry,
  heartbeat, camera freshness and profile persistence checks unchanged.
- `test_observation.py`: seven new tests covering shadow calibration, low
  saturation and subsequent tracking, black rejection, ambiguity, recurring
  HSV variation, alternating misses, moving objects, and video gap reset.
  Existing tests unchanged.
- `README.md`: documented new calibration procedure and limitations.

Validation: 238/238 unittest tests passed (231 previous + 7 new), 28.502 s.
Synthetic images and mocked hardware; not yet verified on Raspberry Pi or
physical robot. No camera worker, brightness, exposure, motion, servo,
docking, observation cue, search state machine, retrieval or full mission
changes. Adaptive mask selection is not neural-network training. Extra masks
can increase processing time on difficult frames; the existing frame age
checks remain active. Existing saved profiles are not overwritten on failure.

## Virtual radius wall (after adaptive ball calibration)

- `exploration.py`: add `LocalGrid.outside_cell` (cached by active radius and cell)
  and `cell_state` (virtual occupancy overlay). A cell whose farthest corner is
  outside the active circle is occupied. All footprint, departure, arc, turn,
  clearance-scoring and map-report queries now use this overlay; raw scan
  integration and stored measurements remain unchanged. Clearance cache includes
  radius. The no-reachable-position message includes the current virtual-wall
  blocked-cell count and active radius. The old axle boundary margin remains.
- `deployment.py`: use effective occupancy in forward/reverse and gate-envelope
  collision checks. `docking.py`: use it in insertion body/clearance checks; the
  saved gate envelope exception cannot bypass a virtual occupied cell.
- `ball_search.py`: use effective occupancy for visibility proxy and diagnostics.
  `retrieval.py`: use it in loaded-turn diagnostics; add early full-mission radius
  check for the closed turn and outward deployment reverse, including conservative
  grid and existing pose tolerances. Default minimum with current geometry is
  1.464693 m (reported rounded up to 1.47 m). Default 1.0 m exploration radius is
  deliberately unchanged, so this default cannot start Full mission with a hard
  wall; 1.5 m can pass the geometric precheck but route feasibility still depends
  on the actual map. No automatic radius enlargement was added. Existing
  observation/search radius defaults and stage-specific map setup are retained.
- `dashboard.html`: describe the radius as a virtual wall; occupied colors reuse
  the existing map rendering. `README.md`: document new behavior and test setup.
- `test_exploration.py`: add two tests covering the wall, raw observations, motion
  and rotation rejection, radius changes and repeated valid scans. Existing
  open-room path/clearance, turn-limit, simulation, closed-gate and narrow-room
  fixtures use 1.5 m rather than 1.0 m so their original intended physical paths
  fit under the new wall semantics. `test_deployment.py`: simulated deployment
  fixture radius 1.0 -> 1.5 m to accommodate the existing outward reverse.
  `test_full_mission.py`: add preflight rejection at 1.0 m; successful start
  and placement fixtures use 1.5 m; loaded and delivery geometry fixtures use
  2.0 m to accommodate the original test ball locations and swept footprint;
  impossible placement test threshold 1.1 -> 1.6 m. No previous test deleted.
- Production configuration unchanged, including all speeds, physical dimensions,
  camera brightness, ball calibration, servo angles, 0.04 m obstacle clearance,
  and the person separation. No new dependencies. 241/241 unit/simulation tests
  passed (238 existing + 3 new), 30.176 seconds. Physical testing pending.

## Adaptive funnel reference and servo command diagnostics (2026-12-14)

Base: `virtual_boundary/BallMate.zip` (241 tests). Operator reported a visible
orange funnel rejected in Full mission, and insufficient mechanical opening.
Compared placement/servo sequence and config to the physically successful
`contact_docking/BallMate.zip`; default +22° / -40°, 0.8° step, 0.08 s interval,
0.5 s settling, GPIO/PWM limits and lease match. The later 0° loaded travel
angle is separate. No demonstrated command-angle regression was found.

- `camera_worker.py`, `detect_funnel`: one mask -> three masks (normal, stronger
  saturation, shadow). New strong S=180, shadow S=110 and V=30. Shadow minimum
  circularity/fill 0.60/0.60; normal/strong 0.50/0.45 unchanged. Candidate score
  area × circularity -> area × circularity × fill. Reject actual contour bounding
  box touching frame rather than extrapolated enclosing circle. Keep top 55%
  center and hue intervals. Ambiguity ratio 0.65 retained; candidates within
  0.35 times winning radius count as same-location candidates. Save filter_mode.
  Original JPEG, ROS QoS, FPS, freshness, ball mode unchanged.
- `deployment.py`: new `consistent_funnel_samples`; _tick keeps up to 30 distinct
  frames (including misses), selects latest-hit-consistent group, requires 15
  hits and a current hit; final summarize_funnel checks unchanged. Clear on
  motion or >1 s gap. Timeout error includes hit/filter/camera diagnostics.
  Opening messages show actual configured start/end and command completion;
  failure after opening retains that command diagnostic. No GPIO behavior change.
- `config.toml`: deployment calibration_timeout 15 -> 25 s; added
  funnel_window_frames=30, funnel_strong_saturation=180,
  funnel_shadow_saturation=110, funnel_shadow_value=30. No existing keys removed.
- `gate_servo.py`: log start/end, setpoint count, interval and settling; log
  completion after final settle; ramp, lease, PWM and detach unchanged.
- `test_deployment.py`: 4 new tests: complete near-edge ellipse versus actually
  clipped contour, shadow and ambiguous candidates, alternating missed frames,
  normal opening worker emits all 79 commands. No prior tests changed.
- `README.md`: corrected current reference rules and added diagnostic instructions.
- `CHANGELOG.md`: this record.

Offline check on cropped visible camera panel from operator screenshot, padded
only below visible region and resized to 640×480: base detector None; new detector
center ~157,94 px, radius ~94 px, saturated mask. This is a screenshot-derived
check, not raw ROS frame or physical calibration. All 245 unittest scenarios
passed (241 existing + 4 new). Physical opening and full mission not retested.
No changes to motion, virtual wall, saved ball profiles, brightness, docking
parameters, loaded travel angle or mechanical safety.

## Full mission: consistent radius and observation side positions
- Physical report: deployment completed, then full mission stopped with `No confirmed observation pose or velocity interface: Waiting for a confirmed side position and swept turning clearance.` Exact on-robot rejecting cells were not captured.
- `config.toml`: exploration radius 1.0 -> 1.7 m. Standalone observation and search radius defaults remain 1.5 m. All other keys unchanged.
- `main.py` (`State.request_motion`) and `dashboard.html`: optional `radius` argument in full command; new Mission radius input initialized from saved exploration settings, validated with existing radius bounds, disabled during mission. No separate Steps run is required. Per-run input is not persisted to disk. Old API calls without radius keep saved defaults.
- `retrieval.py` (`start_full`, `_tick`, `begin_loaded`): retain selected mission radius in `mission_radius`, pass it via observation/search context and docking argument, apply it for collect/deliver. Preflight message directs user to Full mission.
- `observation.py` (`start_observe`, `observation_plan`, `tick_observe`): full mission reuses selected radius instead of fixed 1.5 m; adds side candidate distances 0.9/1.0/1.1/1.2 m and angle 85 degrees when not already present (default candidates previously 0.5/0.6/0.7/0.8 m, 40/55/70 degrees). Candidate order prioritizes smaller distances/angles; all old safety checks unchanged. Rejection diagnostics for start footprint, virtual wall, user clearance, occupied/unknown turn, target clearance, straight route, planning budget. Planning timeout remains 25 s. Independent observation unchanged except diagnostics.
- `ball_search.py` (`start_search`): use mission radius from saved context only in full mission.
- `docking.py` (`begin_docking`): optional mission radius supersedes previous maximum of stage radii; independent docking unchanged.
- Tests: four original 1 m boundary scenarios now explicitly use 1.0 m; three new observation/search tests; full-mission existing tests extended for chosen radius and API field.
- No changes to servo, camera, vision, physical clearances, velocity guard or motion speeds. No physical test of this release.
- Validation: 248/248 unittest tests passed (27.370 s); Python compilation, dashboard JavaScript syntax and Bash syntax passed.


## Autonomous Full mission and closer delivery

Base: `mission_observation/BallMate.zip`. Operator reported the entire previous workflow worked on the physical robot, and requested removal of two manual checkpoints and delivery 15–20 cm closer. No new physical results claimed for this build.

- `retrieval.py`: `finish` now schedules `to_collect` after full-mission docking movement completion, confirmed visual direction and completed servo ramp; schedules `to_deliver` after the existing stationary estimated pickup arrival. `_tick` uses the same bounded inter-stage transition checks (heartbeat, fresh sensors, previous guard and hardware exit, frame, unchanged pose and saved user map) before calling existing `start_collect` / `start_deliver`. `status` no longer advertises manual collect/deliver readiness in Full mission. Independent retrieval retains its original two checkpoints. Stop still aborts pending transitions. Completion signals are command/odometry evidence, NOT mechanical attachment or ball-retention sensors.
- `retrieval.py`: new `delivery_leg_clear` temporarily uses the final straight-leg person gap and restores the previous grid requirement in `finally`. `delivery_pose` checks the original turn-person clearance before testing the closer straight leg. For full delivery only, preferred distance changes from loaded body radius + 0.42 + 0.05 = about 0.79 m to loaded body radius + 0.30 + 0.02 = about 0.64 m. Candidate radii/bearings unchanged; fallback may stop farther away. `Moving with gates` checks the full remaining final leg with the delivery gap, including current LiDAR/map/virtual-wall checks, and caps speed at existing `pickup_speed` (0.025 m/s instead of 0.04 m/s). `Settling gate travel` checks the actual final modeled person gap. Normal 0.42 m gap and turn speed remain unchanged; no turn after close approach.
- `config.toml`: added `[retrieval].delivery_person_gap = 0.30` m (validated range 0.30–0.42 m). No existing key changed or removed. The 0.02 m final target margin replaces 0.05 m only in Full mission delivery. The 0.30 m gap is relative to a saved user point, not an actual tracked body.
- `main.py`: external collect/deliver commands are no longer accepted while Full mission is active (cancel remains allowed), because transitions are managed by the robot-side controller.
- `dashboard.html`: removed the two Full mission checkbox/button blocks, related event handlers, readiness and reset logic. Added progress mapping for `to_collect` and `to_deliver`, and explicit prototype/estimated mechanical state notice. Initial setup confirmation and Stop remain. Independent retrieval controls unchanged.
- `test_full_mission.py`: updated two existing tests for automatic docking and collection transitions. Added three tests: incomplete docking cannot trigger collection; Stop cancels pending automatic collection; closer delivery preserves turn gap and rejects live obstacles. Integrated simulated capture/return runs automatically without calling the two continuation commands.
- `README.md`, `CHANGELOG.md`: documented the automatic workflow, changed delivery geometry, speed and limitations.

Tests: 251 passed (248 baseline + 3 new), Python unittest discovery. Simulated transitions/odometry, not physical validation of the new behavior. The original 1.7 m mission radius, 4 cm obstacle margin, 0-degree travel servo position, 22-degree closure, docking profile, camera brightness, all detectors and independent velocity guard remain unchanged. First test with no person in the movement area, a dummy user point and physical stop available. No automated confirmation of attachment/retention, no automatic ball release.

## Observation route recovery (after autonomous_mission)

Operator reported `Observation route blocked; recovery timed out` on hardware.
The screenshot does not identify which collision predicate triggered it. The old
observation controller rechecked the same blocked straight segment until timeout,
without selecting a different viewing pose. No hardware diagnosis is claimed.

- `observation.py`: `observation_plan` now rejects previously blocked targets
  within the existing position tolerance (0.04 m) and includes the minimum
  stopping lookahead (0.035 m/s * 1 s + 0.035 m = 0.07 m), minus the existing
  half pose tolerance (0.0175 m), in the planned corridor (extra 0.0525 m of
  clearance checked, not extra commanded travel). The planned movement distance
  itself is unchanged. `start_observe` initializes route-recovery state.
  `tick_observe` switches to `Replanning observation` when the straight route
  becomes blocked before a segment or when `do_segment` returns False. The
  recovery sends zero velocity, discards the segment and turn state, stores the
  failed target and scans the existing side-position candidates from the current
  measured pose, one distance/angle pair per tick within the existing planning
  budget (0.18 s). It waits for stationary odometry (0.5 s), safe current
  footprint and turning clearance, full rotation LiDAR coverage and 3 distinct
  fresh clear scans. Up to 2 alternative-route attempts (existing max_replans),
  each bounded by the existing 15 s recovery timeout and 120 s positioning
  deadline. Heading corrections retain their separate existing limit. Reports
  occupied, unknown and virtual-wall cells and the user-clearance test for the
  checked forward corridor. Stop, hardware faults and stale sensor checks remain.
- `dashboard.html`: recognizes Replanning observation as active; no conflicting
  start controls during this state.
- `test_observation.py`: two new simulated tests: a new occupied cell blocks the
  chosen corridor and an alternative target is selected without deleting the
  obstacle; a blocked current turning envelope remains stationary until timeout.
- `README.md`: recovery behavior and limitations.
- `CHANGELOG.md`: this entry.

No configuration changes, no reduced physical envelope, no ignored obstacles,
no change to the 0.04 m furniture buffer or user clearance, virtual wall,
velocity guard, docking, cameras, servo angles, ball vision, search, pickup,
closer delivery or autonomous transitions. Direct alternative observation legs
only, not a general multi-waypoint obstacle planner. Hardware test pending.
All 253 unittest cases passed (251 existing + 2 new), no old tests modified.

## 2026-12-15 — docking alignment / IP

Base: operator-supplied `BallMate (23).zip`. The operator reported that the docking target needs to be farther forward and 3–4 cm farther left. These adjustments are experimental and have not been physically verified.

- `config.toml`: default IP `10.40.185.176` -> `10.35.189.176`; standalone extension 0.03 -> 0.04 m; retrieval extension 0.04 -> 0.05 m; added `[docking].left_offset = 0.035` m. Existing 1.5° yaw bias, all other settings, and the runtime IP override remain unchanged.
- `docking.py`: added `shift_left()` (local-frame translation, unchanged yaw); `__init__` validates the offset in [0, 0.04] m and the standalone extension in [0, 0.04] m (old max 0.03); `begin_docking()` uses the same translated reference and insertion target and preserves original recorded poses, accepts retrieval extension 0.03–0.05 m (old upper limit 0.04). Stores `dock_reference_depth`, `left_offset`, `approach_reference`; checks image X residual against expected parallax `fx*left_offset/max(0.15, reference_depth)` (`expected_shift_px`, `adjusted_dx` in visual diagnostics). The old yaw correction, 0.025 m insertion corridor and 0.0873 rad heading limits are unchanged, as are live occupancy, LiDAR, virtual wall, user separation, progress and servo checks.
- `retrieval.py`: `start_full()` and `start_retrieval()` validate the new 0.05 m upper bound. Full mission placement reserve now uses hypot(push_distance + extension, left_offset), previously the forward sum only. No other retrieval, observation, camera or delivery logic changed.
- `test_docking.py`: original hardware-free scenarios explicitly retain their previous geometric defaults (0 lateral shift, 0.03 m extension); invalid extension case now tests 0.05 m standalone; simulated image parallax for new-profile tests; added three tests for both current profiles, rotation-invariant offset and obstacle stop. `test_retrieval.py`, `test_full_mission.py`: updated expected extension values for current profiles.
- `README.md`: new IP, offset, forward limits and test guidance. No profile file was present in the supplied ZIP; no saved profiles were generated or removed.

- Verification: `python -m unittest discover -q`: 256 tests passed (47.482 s); Python compilation and Bash syntax passed. No physical robot test performed.

## LiDAR map: intermittent free-ray evidence (2026-12-15)
Base: `docking_alignment/BallMate.zip`. Operator reports unexpected red cells in an apparently empty area. Screenshot alone does not identify the raw laser returns or odometry cause.
- `exploration.py`: `LocalGrid.__init__` adds `scan_index`; `free_votes` changes from consecutive count to recent accepted-scan indices. `integrate` retains free evidence across unobserved scans, expires it after eight accepted scans, and clears an occupied cell after three positive free observations with no intervening hit. A new hit still blocks immediately and resets its evidence; invalid scans do not add votes, unknown cells are not cleared by time, and the virtual wall is unchanged. Existing ray tracing, TF, sensor freshness and collision checks are unchanged. `map_snapshot` distinguishes virtual wall (`#`), latest hit (`H`), remembered obstacle (`M`), and rejected motion (`X`/`!`).
- `config.toml`: adds `[exploration] clear_window_scans = 8`; `clear_confirmations = 3` unchanged. No other values changed.
- `dashboard.html`: legend and mission map distinguish wall, latest scan hits and remembered obstacles. Mission map also reports snapshot age and live/stopped status. All occupied categories still block movement.
- `test_exploration.py`: three new tests for intermittent free observations, reset on a new hit, expired/invalid evidence; existing snapshot test additionally checks hit and memory symbols.
- `README.md`: map diagnostics and clearing behavior.
- `CHANGELOG.md`: this entry.
No changes to docking offsets, IP, gates, camera, speeds, safety clearances, sensor freshness thresholds, person exclusion, or motion state machines. No physical validation; persistent raw false returns, motion distortion, or odometry error require separate scan/TF diagnostics. No automatic deletion of occupied cells without free evidence.

Validation: all 259 unittest tests passed (44.535 s in the local test environment); Python compilation, JavaScript syntax and Bash syntax passed.

## 2026-12-15 — docking offset fine tuning
Base: `lidar_map_fix/BallMate.zip`. Operator reports the lateral correction works physically but 3.5 cm is too large.
- `config.toml`: `[docking].left_offset` 0.035 -> 0.015 m for all docking profiles. Existing yaw bias 1.5 degrees, standalone extension 0.04 m, retrieval extension 0.05 m, IP and all safety settings unchanged.
- `test_docking.py`: update the current-profile simulation's lateral target and expected image parallax check for 0.015 m. Historical explicit 0.035 m geometry test retained.
- `README.md`: update the three current offset references. No motion implementation changes.
- Validation: 74 tests passed (`python -m unittest -q test_docking test_full_mission test_retrieval`, 19.340 s). Full suite not rerun; new offset not physically verified.

## 2026-12-15 — signed docking adjustment ranges
Base: `docking_offset_15mm/BallMate.zip`.
- `docking.py`: offset validation [0, +0.04] -> [-0.08, +0.08] m. Add explicit yaw-bias validation [-10, +10] degrees (previously no explicit bias range). Nonfinite values are rejected by the range checks. Existing signed translation, image compensation and corridor clipping unchanged.
- `config.toml`: document signed ranges; actual values remain +0.015 m and +1.5 degrees. All other settings unchanged.
- `test_docking.py`: three new tests for signed ranges and invalid values, bounded yaw of either sign, and both standalone and retrieval-profile approaches with +/-0.06 m translation in simulation.
- `README.md`: signed tuning guidance and limitations. Larger requested offsets are not verified to fit the real docking slot; actual heading remains bounded. No hardware validation or relaxation of safety checks.
- Validation: all 262 hardware-free tests passed (38.600 s); Python compile and Bash syntax checks passed.

## 2026-12-15 — side-clipped funnel detection during docking
Base: `signed_docking/BallMate.zip`. The operator reports a useful rightward
offset of 0.06 m and left yaw bias of 0.2 degrees but the funnel is clipped on
the left of the image.
- `camera_worker.py`: docking-only ellipse reconstruction for a single vertical
  edge; exclude frame-edge points, require reference radius 0.60–1.45x, axis
  ratio >=0.65, 90th percentile normalized radial residual <=0.13, arc >=150
  degrees, visible fraction 0.43–0.99 and silhouette IoU >=0.85. Full-contour
  detection and initial calibration retain their existing criteria. Detection
  metadata adds `partial`; candidate ambiguity and HSV analysis remain active.
- `docking.py`: passes saved funnel radius to the worker only for docking;
  reports `partial_hits` in the stable-frame match and a status message.
  No movement, turning, servo or corridor changes.
- `config.toml`: `left_offset` +0.015 -> -0.06 m, `left_bias_deg` +1.5 -> +0.2
  degrees, as reported by the operator.
- `test_deployment.py`: two tests for clipped-center reconstruction and
  rejection of fragments/rectangles/ambiguity/wrong size.
- `test_docking.py`: explicit historical parameters for historical simulations;
  new image-based simulated docking test for both profiles.
- `README.md`: current settings and limitations.
The supplied screenshot, cropped to its displayed camera image and resized to
640x480, returns no detection in the old mode and a reconstructed center of
(45.66, 157.32), radius 94.23 px in docking mode with a test reference radius
of 90 px. The actual saved calibration is unavailable. Hardware not tested.

## 2026-12-15 — reject background funnel matches and robust clipped arc
Base: `partial_funnel_docking/BallMate.zip`. User reports a false distant
orange match, radius ratio 0.40, followed by direction confirmation timeout.
- `camera_worker.py`: direct clipped ellipse fit now requires 90th percentile
  residual <=0.075 and median <=0.03 (previously 0.13 and no median check);
  on failure try up to 100 reproducible 12-point hypotheses with 65% support
  within normalized radial error 0.055. Rank valid fits by arc support and
  residual, preserve silhouette IoU >=0.85, visibility 0.43–0.99, 150-degree
  arc, aspect ratio and radius limits. All docking candidates, including
  complete contours, must match radius ratio 0.60–1.45 and saved hue.
  Restrict partial hue statistics to fitted ellipse. Calibration unaffected.
- `docking.py`: pass reference hue and tolerance to camera; independently
  reject out-of-range radius ratios before computing a heading. Preserve
  rejection detail at timeout; report observed/expected center, adjusted
  pixel error, radius ratio and hue difference. No motion changes.
- `test_deployment.py`: two tests for contaminated clipped arc plus background
  distractor and wrong-sized/colored complete contours.
- `test_docking.py`: reject ratio 0.40 even when horizontal bearing is valid.
- `README.md`: document new checks. Config unchanged, including -0.06 m
  offset and +0.2 degree bias.
Screenshot camera crop (x31:522, y226:595), resized to 640x480: previous
algorithm selects center (397.79,75.81), radius 24.96 px; updated detector
selects (57.21,161.43), radius 84.85 px with illustrative reference radius
62 px and hue 14. Actual saved calibration and raw camera frame unavailable.
No physical hardware test; a genuine residual direction mismatch still stops
rather than attempting unverified insertion.

## Repeatable docking alignment
Base: funnel_identity_fix/BallMate.zip. User reports varying final lateral
position between tests with unchanged parameters.
- config.toml: docking reference_frames 5→9, reference_hits 3→7, center_spread
  8→4 px, max_visual_corrections 2→5, visual_turn_tolerance 0.012→0.004 rad,
  timeout 150→210 s. Added fine angular speed bounds 0.015–0.06 rad/s, two
  confirmation windows, final reference position/angle tolerances 0.010 m/rad.
- docking.py: deterministic largest consistent group selection with pairwise
  center spread check; final return waypoint tighter, near-target fine turns
  use smaller minimum and maximum angular speed; fine rotation progress
  threshold 0.004→0.001 rad. Frame collection movement thresholds 8→3 mm
  and 0.025→0.004 rad; no timeout extension on pose reset. Two independent
  stable windows required within angle tolerance; correction budget exhaustion
  cannot authorize insertion with residual error. Report final odom error.
- dashboard.html: target heading, residual heading, correction/stability
  counts and final lateral error.
- test_docking.py: three new tests for frame order/noise, repeated simulated
  endpoints and nonconvergence. Original five-frame geometry tests explicitly
  keep their old matching window to preserve their test intent.
- README.md and CHANGELOG.md: document changes. No changes to funnel detector,
  initial calibration, servo angles, insertion speed/depth or safety limits.
  Default offset -0.06 m and bias +0.2 deg retained. Physical test pending.

## Adaptive docking convergence
Base: repeatable_docking/BallMate.zip. Physical trials reported 0.45 and
-1.2 deg residual stops, with improved overall alignment.
- config.toml: max_visual_corrections 5 -> 8; visual_relax_after = 3;
  visual_residual_tolerance = 0.010 rad (0.57 deg). Precision turn
  tolerance remains 0.004 rad; both fixed calibration parameters unchanged.
- docking.py: bounded residual acceptance after three corrections only;
  preserve original target agreement, independent windows, corridor and
  motion checks. Expose active residual tolerance and relaxed flag. Validate
  residual cap and budget; include active limit in convergence error.
- dashboard.html: display residual / allowed angle.
- test_docking.py: add stable 0.45 deg residual, unstable residual and
  convergence after six corrections; existing nonconvergence test uses
  persistent 1.2 deg residual and updated budget. Simulated targets are
  not physical motor or camera measurements.
- README.md and CHANGELOG.md: document configuration and limits.

## Faster damped docking
Base: adaptive_docking/BallMate.zip. User reported back-and-forth visual
correction and a rejection at 49.9 px after offset (radius ratio 1.02,
hue difference 0.0). At the nominal focal length, that is 5.14 deg, above
the previous 5 deg raw observation gate.
- config.toml: reference_frames 9 -> 7, reference_hits 7 -> 5 (center
  spread still 4 px), max_visual_corrections 8 -> 4, visual_turn_tolerance
  0.004 -> 0.006 rad, new visual_aim_tolerance 0.012 rad,
  visual_relax_after 3 -> 1, visual_residual_tolerance 0.010 -> 0.016 rad,
  new visual_observation_yaw 0.14 rad, visual_min_turn_speed 0.015 -> 0.025
  rad/s, visual_max_turn_speed 0.06 -> 0.10 rad/s.
- docking.py: separate observation gate from the original saved-heading
  bound; retain geometric and appearance checks. Use the aim tolerance for
  independent target-window agreement and the initial residual gate. Halve
  a correction on sign reversal, using the undamped residual for acceptance.
  Visual turn gain 0.8 -> 1.2; after settling within aim tolerance, remeasure
  rather than chase the same motor target. Report commanded correction and
  corrected rejection angle. Keep LiDAR, odom, user and insertion checks.
- test_docking.py: add 49.9 px observation/corridor regression, acceptance of
  a small stable residual without a turn, and damped reversal convergence.
  Legacy 9-frame and 8-correction tests explicitly retain their former
  thresholds; repeatability test checks the active visual acceptance bound.
  Slowdown sampling assertions account for up to two 0.1 s simulation ticks
  (6 mm at 0.03 m/s); the actual slowdown settings and algorithm are unchanged.
- README.md and CHANGELOG.md: document the current defaults and limitations.
  No physical test performed. Offset -0.06 m, bias +0.2 deg retained.

### Read-only near-return LiDAR diagnostic
- Added `lidar_diagnostic.py` and two offline unit tests in `test_lidar_diagnostic.py` to identify persistent near returns in the robot frame using exact-time TF.
- Added instructions to README. No change to controller, map filtering, docking, configuration, or obstacle protection. Hardware scan comparison remains required.

## Return drift recovery and continuous observation/search camera

Base: `lidar_near_diagnostic/BallMate.zip` (fast damped docking plus diagnostic tools).
- `docking.py`: before contact, stop on travel drift or waypoint overshoot;
  allow at most two checked return replans from the settled measured pose,
  after a newer transformed scan. Keep existing route/turn/user checks, drift
  limits, docking approach and insertion limits. Include remaining distance,
  along-track error, lateral drift and heading error in recovery diagnostics.
- `observation.py`, `ball_search.py`, `retrieval.py`: only on a confirmed shot
  in Full mission, retain the existing ball-mode camera worker and its preview
  directory/id, stop the old velocity guard and verify its exit before search.
  Reuse only the identical saved profile and live worker. Reset search evidence;
  the normal stationary fresh-frame checks remain. A stopped worker uses normal
  camera startup; abort/fault closes the camera. Independent steps still stop
  their camera. The camera stops normally at the end of search before docking.
- `dashboard.html`: recognize Recovering docking travel as active (Stop remains available).
- `test_docking.py`, `test_full_mission.py`: four regression tests for drift,
  bounded recovery, camera handoff and stop during handoff.
- No config, mapping, LiDAR, detector, servo, insertion or clearance changes.

### Remote startup regression after return/camera fix
- `main.py`: updated the exact observation import removed when assembling the
  remote monitor to include `Exploration`. No change to SSH authentication,
  network parameters, timeouts, heartbeat, ROS launch or motion control.
- `test_ballmate.py`: added an isolated interpreter test that executes the
  compressed remote loader without a project directory and checks the class
  hierarchy; the previous compile-only test could not catch this error.
- `README.md`, `CHANGELOG.md`: documented the reproduced startup error and fix.
- All previously implemented camera handoff, return recovery, and saved
  coordinates remain unchanged. Local hardware-specific edits are not in
  the supplied archive; use the one-line patch to preserve them.

### Full mission final pickup visibility and alignment
- `config.toml`: operator-selected docking reference position tolerance 0.010 -> 0.005 m, left offset -0.06 -> 0.00 m, yaw bias 0.2 -> 0.6 deg. Added Full-only `pickup_right_extra = 0.055` m, an empirical extra rightward axle correction, not a change to physical gate geometry.
- `retrieval.py`: Full-only stationary closure -44 -> saved closed (+22 by default), live camera during travel to the remembered ball, fresh stationary confirmation and up to four slow checked search views (+12, +24, -12, -24 deg; maximum 0.10 rad/s, within existing 30 s visual timeout). After a valid target and aligned heading, stationary opening to the existing 0 deg capture angle, then the existing slow pickup leg and closure for delivery. Standalone retrieval retains its original sequence. Delivery candidate radius uses maximum longitudinal extent instead of circumscribed radius, retaining 0.02 m target reserve, 0.30 m final straight-leg gap, 0.42 m turn gap, and all existing obstacle checks.
- `dashboard.html`: Full step 6 label and two active servo phases; Stop remains active.
- `test_full_mission.py`: updated expected servo sequence and delivery geometry; added closed-gate visibility, live camera, reacquisition and no-blind-pickup cases.
- `README.md`: updated Full mission instructions. Other files unchanged. Hardware-specific local LiDAR changes not present in archived baseline; preserve them when merging. Physical fit, empirical correction and camera visibility after closure require verification.

### Bounded loaded-travel backoff after drift
- `retrieval.py`: on Full mission loaded travel drift before final pickup or on delivery, stop and settle, check fresh rear LiDAR coverage and the asymmetric swept footprint (including command-lease reserve), reverse 0.02 m at up to 0.015 m/s, settle and replan to the unchanged target. One attempt per loaded stage; no retry during open-gate final pickup, unsafe/unknown space, stale sensors, or exhausted attempts. Normal person clearance applies throughout reverse and subsequent turns. Existing drift thresholds, forward speeds, servo, geometry, camera handling and saved positions unchanged. The loaded velocity guard accepts only straight reverse at up to 0.015 m/s in Full mission.
- `dashboard.html`: three active backoff phases, keeping Stop available.
- `test_full_mission.py`, `test_retrieval.py`: successful recovery with target preservation, blocked rear, retry limit, no automatic pickup-contact retry, asymmetric footprint/person checks and guard settings.
- `README.md`: described recovery and local hardware-edit preservation. Physical validation still required.

### Pickup corridor recovery and shared calibration
- retrieval.py: replace immediate pickup-opening rejection with stationary
  fresh-scan recovery (existing 15 s, three clear map updates); report live,
  remembered, unknown and virtual-wall counts, coverage and person gap.
  Check actual settled heading; allow one checked realignment if its endpoint
  would miss the target. No physical or user clearance reduction.
- Independent Steps retrieval now closes fully, keeps the camera during travel,
  scans for the ball, applies the same signed lateral correction, reopens for
  capture and uses the same bounded 2 cm backoff. Manual checkpoints remain.
- config.toml: add `pickup_forward_extra = 0.0` (0–0.05 m), permit signed
  `pickup_right_extra` (-0.06–+0.06 m); existing default +0.055 unchanged.
  Docking offset, angle and 5 mm reference tolerance unchanged.
- dashboard.html: show shared pickup action and active corridor-check state.
- test_retrieval.py: update standalone expectations, test transient/persistent
  pickup obstruction and +4 cm target extension without shrinking envelope.
- README.md: document shared tuning and recovery.

### Memory-first pickup verification
- retrieval.py: preserve original world ball coordinates separately; travel
  to existing staging target, remove unconditional old-yaw arrival turn,
  derive view bearing from actual stopped pose and saved ball. No arrival
  turn within 18 degrees; otherwise turn towards saved position. Replace
  +/-12/24 degree scan with saved bearing and +/-10 degree views, skipping
  redundant turns; minimum 3 s observation, existing 30 s budget. Require
  two independent five-frame windows agreeing within 3 cm in odom and
  within existing 15 cm memory gate. Retain memory for <=2 cm corrections;
  otherwise commit the agreed estimate once. Stop camera before final
  alignment and pickup. No blind pickup, no camera chasing after a matching
  estimate; preserve existing geometry, motion, servo and clearance checks.
- dashboard.html: update independent retrieval description/button.
- test_retrieval.py: small jitter, two-window confirmation and conflicting
  estimate tests. test_full_mission.py: assert memory-centred bounded scan.
- README.md: describe memory-based sequence. config.toml unchanged.


### Simple one-turn pickup and sensor recovery
- retrieval.py: use a camera-centred 30 cm staging pose derived from the
  saved world ball and camera extrinsics; no gate offset or arrival scan.
  One stable five-frame/three-hit window freezes the updated ball and
  pickup pose, camera off, one final alignment (or none when aligned),
  fresh corridor check, stationary opening, straight pickup and existing
  closing/delivery. No repeat aiming turn. Both modes share this path.
- retrieval.py: preserve the prior temporary LiDAR/odometry recovery;
  stop with zero velocity, wait for fresh data and distinct maps, resume
  the original checked target, stop on persistent loss or an active
  interrupted servo ramp.
- config.toml: visual_standoff 0.40 -> 0.30 m, pickup_right_extra
  0.055 -> 0.0 m (nominal gate_left stays 0.05 m), pickup_forward_extra
  supports signed values within the existing effective geometry bounds.
  Retain user-reported exploration radius 1.9 m and max_pickup_travel
  0.80 m. No docking/servo/camera/geometry changes.
- test_retrieval.py and test_full_mission.py: test camera-centred view,
  frozen estimate, single turn, no scan for missing/mismatched ball,
  no turn when already aligned, signed tuning and sensor recovery.
- dashboard.html and README.md: describe the new pickup sequence.
