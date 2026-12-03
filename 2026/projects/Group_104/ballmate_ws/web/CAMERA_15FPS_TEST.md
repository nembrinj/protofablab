# Camera worker / 15 FPS test

Full consolidated project, based on BallMate_Consolidated_2026-12-02.zip. All prior mission, gate departure, sensor pause and time-sync changes are retained. No ROS navigation, motion or safety thresholds changed. Gates are still virtual; real servo commands are not sent.

The running robot camera was observed with `/dev/video0`, `mjpeg2rgb`, 640x480, `framerate:=30.0`, managed by `ballmate-camera.service` via `/usr/local/bin/ballmate-camera.sh`. The exact contents of that script and supported camera rates have not yet been inspected. The new configuration helper only changes a single explicit numeric `framerate:=...` in that script; otherwise it stops without changing anything. It backs up the original, restarts only that service and attempts rollback if service/process verification fails. It does not install packages, start another camera, change network or clock settings, or save passwords. Run while robot is stopped and dashboard/SLAM are closed, with authorization to change the shared robot. `15` is a requested rate, not proof of actual capture FPS; confirm visually and in diagnostics. To return to the previous requested rate, run with `30` (the original script is also backed up as `/usr/local/bin/ballmate-camera.sh.ballmate-backup`). If 15 FPS is unsupported or still overloads the link, test 10 FPS instead.

## Install and test

1. STOP ALL, Ctrl+C dashboard; stop Bringup. Back up the previous project. Extract the full archive **over** the existing `~/ballmate_ws/web` files; retain `.venv`, `logs`, `maps`, `camera_calibration.json`, `vision_settings.json` and other local user data. Do not delete these.
2. From the laptop, run `bash configure_camera.sh 192.168.1.104 15` once (SSH and sudo prompts). If the helper reports an unexpected script, inspect `sudo cat /usr/local/bin/ballmate-camera.sh` on robot; do not force an edit. If camera fails or is unsupported, use 10 or restore 30.
3. Start `bash run_robot.sh` in terminal 1; wait for Bringup. Start `bash start.sh` in terminal 2. Ctrl+F5 in the browser.
4. Camera & Vision: confirm JPEG, received and processed FPS, payload and processing time; target 12–15 FPS if network and CPU allow it. No raw fallback unless explicitly opted in. The numbers are measured at the laptop; actual camera capture rate/browser display rate are not guaranteed. `dropped_frames` counts replacements in the pending worker slot, not network losses. `capture_age_s` is the image stamp age at processing completion (diagnostic only; clock offset affects it). Existing camera control freshness uses received-frame age. Resolution and detection/calibration logic remain unchanged. Verify calibration at 40 cm if resolution, mount or optics changed.
5. Start Mission & Mapping, keep robot stationary with camera running for 30–60 s. `bash diagnose_localization.sh` in another laptop terminal. Check ROS sensor age, maximum receive gaps, map and TF; no motion if sensors are not healthy. Compare with camera-disabled baseline. For vision metrics: `curl -s http://localhost:8000/api/status | python3 -c 'import json,sys; s=json.load(sys.stdin); print(json.dumps({"vision":s["vision"],"ros_health":s["ros_health"]},indent=2))'`.
6. Test individual mission buttons in FULL_CYCLE_TEST.md and GATE_DEPARTURE_TEST.md, with virtual gates, no person in the movement area. If 15 FPS still creates delays, stop motion, try 10 FPS; further investigation may require a dedicated video transport or a better network. Do not disable safety thresholds.

## Implementation

`camera.py`: ROS callback stores only the newest pending message; a single worker decodes and runs existing ball, ArUco, sock-patch and JPEG preview processing, capped at 15 starts/sec. OpenCV internal worker count is limited to one. Old pending frames are replaced, rather than accumulated. `app.py`: asynchronous MJPEG output emits each new encoded frame once instead of polling at 10 Hz; no promise of browser-rendered FPS. `static/app.js`: metrics; `configure_camera.sh`: optional source rate setting. No new pip or ROS dependencies.

References: Group_105 design (latest frame worker / source capture 15 FPS) as discussed in project; official usb_cam https://github.com/ros-drivers/usb_cam .

Offline verification: 59 Python tests, dashboard heartbeat regression checks, Python/JS/Bash syntax. Physical robot and actual remote service reconfiguration have not been tested here.

**Superseded implementation note:** the native ROS camera update removes the worker's artificial 15 FPS limit (the source is still 15 FPS), uses a separate camera executor, and checks capture timestamps for freshness. See CAMERA_ROS_FIX.md for current behavior.
