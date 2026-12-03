> Historical baseline: superseded by [CAMERA_15FPS_TEST.md](CAMERA_15FPS_TEST.md). The current worker limit is 15 FPS, and the source-rate helper is included.

# Camera network test (2026-12-02)

Apply over Full Cycle + Sensor Pause Fix + Sensor Status Fix + Gate Departure Fix. The consolidated archive includes all changes and run_robot.sh. No change to robot motion, map or time safety thresholds. Tests are offline only.

The camera-disabled physical experiment was stable. This supports, but does not prove, a network/CPU bottleneck. The previous receiver subscribed to raw video after two seconds without compressed frames. Raw RGB at 640x480 and 30 FPS represents about 221 Mbit/s of payload before overhead. Receiver-side frame throttling alone cannot reduce incoming Wi-Fi traffic.

New default: only `/image_raw/compressed` (BEST_EFFORT, depth=1); no automatic raw subscription. Process at most 8 FPS (125 ms minimum interval). Camera status shows received/processed FPS and approximate received payload Mbit/s (rolling four seconds; not total network traffic). No image resizing, so existing focal length remains applicable if source resolution stays unchanged. `BALLMATE_CAMERA_DISABLED=1` still disables both subscriptions. `BALLMATE_CAMERA_ALLOW_RAW=1` is an explicit diagnostic opt-in, not recommended on weak Wi-Fi. No changes to the camera service on the robot.

1. Stop dashboard and SLAM. Leave synchronized Bringup running. `bash start.sh`, Ctrl+F5, Camera & Vision. Confirm Live (JPEG), FPS and payload. If Offline (JPEG only), do not turn on raw fallback to hide the problem.
2. On the robot SSH shell, inspect the actual camera service and supported configuration (do not start a second camera):
   `systemctl cat ballmate-camera.service`
   `ros2 param get /usb_cam framerate`
   `ros2 param get /usb_cam image_width`
   `ros2 param get /usb_cam image_height`
   `ros2 param get /usb_cam pixel_format`
   `ros2 param get /usb_cam video_device`
   Source Jazzy and export ROS_DOMAIN_ID=104 if necessary. Check that /image_raw/compressed has a publisher. If the service is not found, inspect the actual camera process (`pgrep -af usb_cam`).
3. Target 640x480, 10 FPS, compressed JPEG. Inspect actual supported formats (e.g. v4l2-ctl --list-formats-ext for the real device if installed). Change the existing camera service/config only after identifying it; use supported format/rate and restart that single service while stopped. Do not assume live parameter changes reconfigure capture. If compressed transport is absent, check image_transport_plugins on robot; installation needs package access and permission. Do not modify the shared robot without teammate/instructor agreement.
4. Stationary test with mapping and camera for 30-60s, `bash diagnose_localization.sh`. Compare to camera-disabled baseline. Check `/api/status` ros_health, last_sensor_issue, map_age_s, map_received, map_rejected, and vision. Do not move with stale sensors. If source reduced FPS still causes delays, test 5 FPS or a dedicated stable local Wi-Fi; consider processing video on robot and sending only detections later. No need for Internet except package installation/NTP.
5. Recalibrate at 40 cm if resolution, camera mounting or optics change. Check ball detection and ArUco before navigation. With virtual gates and floor mark, test each mission button; real gates/servo control are not implemented.

Documentation: https://github.com/ros-drivers/usb_cam ; https://docs.ros.org/en/jazzy/Concepts/Intermediate/About-Quality-of-Service-Settings.html ; https://docs.clearpathrobotics.com/docs/ros2humble/ros/config/camera_compression/
