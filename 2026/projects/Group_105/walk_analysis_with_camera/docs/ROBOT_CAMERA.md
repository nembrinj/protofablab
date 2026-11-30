# Group 105 TurtleBot3 camera setup

The Logitech plugs into the TurtleBot3's Raspberry Pi. The Pi serves JPEG frames over a local HTTP socket, SSH forwards that socket to your laptop, and Notebook 02 runs the selected pose model. This camera workflow has no ROS dependency and needs a reachable network between the two devices. Public internet access is unnecessary once dependencies and model weights are installed.

## 1. Connect to the robot

Power on your TurtleBot3 and put your laptop on the same ProFab network. Use the IP on **your robot's label**, as described in [Assignment 2](../../../../assignments/AN_02/html/AN_02_ROS.html#cb26). Run this in a laptop terminal, substituting your robot's IP for `ROBOT_IP` and its username if different:

```bash
ssh ubuntu@ROBOT_IP
```

If SSH times out, check the robot's current IP with `hostname -I` on its console and verify both devices are on a network that allows them to connect to each other. If SSH reports permission denied, verify the account and credentials for your robot.

## 2. Identify the Logitech on the robot

Plug the Logitech into the Pi. In the SSH terminal:

```bash
sudo apt update
sudo apt install python3-opencv v4l-utils
v4l2-ctl --list-devices
v4l2-ctl -d /dev/video0 --list-formats-ext
```

Replace `/dev/video0` with the capture device listed under Logitech. A webcam can list multiple device nodes. Use one that lists video formats. If the right node is busy, stop any camera app or ROS camera node already using it.

## 3. Copy and start the camera server

In a **laptop terminal**, from the `walk_analysis_with_camera` folder:

```bash
scp scripts/robot_camera.py ubuntu@ROBOT_IP:robot_camera.py
ssh -o ExitOnForwardFailure=yes -L 127.0.0.1:8081:127.0.0.1:8081 ubuntu@ROBOT_IP
```

In the SSH shell opened by the second command:

```bash
python3 ~/robot_camera.py --device /dev/video0
```

Leave this terminal open. In your laptop browser, open `http://127.0.0.1:8081/frame.jpg`. Refresh and check that the view changes when you move in front of the camera. If the SSH local port is already in use, change the first `8081` in the `-L` argument and match that value in the URL and notebook setting.

## 4. Run the pose notebook on the laptop

Use VS Code opened on the laptop itself with a local Python 3.12 environment. The notebook kernel and SSH tunnel must share the same loopback interface. If you normally use a remote workspace or container, open a local copy of the project for these steps and copy your existing `models/` weights if available.

From the local project folder, create a virtual environment with Python 3.12:

```bash
python3.12 -m venv .venv
source .venv/bin/activate
python -m pip install -e .
python -m walk_analysis download-model --model mediapipe
```

On Windows, use `py -3.12 -m venv .venv` and run the install and model commands with `.\.venv\Scripts\python.exe` in place of `python`. If the local project already has working weights, skip the download.

1. Open [Notebook 02](../notebooks/02_live_webcam_pose.ipynb) and select the local `.venv` kernel.
2. Run the cells in order through step 4. In the settings cell, set `CAMERA_SOURCE = "robot"` and leave `ROBOT_CAMERA_PORT = 8081` unless you changed the tunnel's local port.
3. Open `http://127.0.0.1:8765` in your laptop browser and click **Start pose test**.
4. Stand where the camera sees your full body and feet. Start with MediaPipe Lite. The skeleton overlays the received image and the notebook prints the path to the pose log under `outputs/`.
5. To finish, stop the test, run Notebook 02's final cleanup cell, and press Ctrl+C in the robot camera terminal. Type `exit` to close the SSH tunnel.

If the JPEG loads in your laptop browser but the pose page reports the robot camera is unavailable, verify that the selected notebook kernel runs in the same environment as the SSH client. If frames arrive but the skeleton is missing, check the full-body framing and lighting. If the preview lags, lower `TARGET_FPS` in the notebook settings and rerun the server cell.
