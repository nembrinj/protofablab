# BallMate — quick start

**Hardware:** TurtleBot3 Burger + USB Logitech Brio 105. **Software:** ROS 2 Jazzy, Ubuntu 24.04, Windows + WSL2, Python FastAPI. ROS domain: **104**.

## 1. Connect to Wi-Fi

The laptop and TurtleBot must connect to the **same network**.

- **At home:** turn on your phone's Wi-Fi hotspot. Connect both the laptop and TurtleBot to the hotspot SSID.
- **At university:** connect both devices to the course Wi-Fi (e.g. the ProFab network). Do not use separate guest networks with client isolation.
- **Windows laptop:** in PowerShell, `netsh wlan show interfaces` shows the current Wi-Fi SSID.
- **On TurtleBot:** `nmcli connection show --active` shows the active Wi-Fi profile; `ip -4 addr show wlan0` shows its IP address. `nmcli connection show` lists saved connections. NetworkManager can reconnect to saved profiles automatically.
- **If the robot IP is unknown:** check connected devices in the phone's hotspot settings or try `ssh ubuntu@tbot.local` if mDNS is available. Once connected, run `hostname -I`. The IP may change when switching networks.

To configure a *new* phone hotspot profile **while the robot is locally accessible**, use:

```bash
sudo nmcli device wifi connect "YOUR_HOTSPOT_SSID" password "YOUR_PASSWORD" ifname wlan0
```

**Warning:** changing the robot's Wi-Fi over SSH disconnects your SSH session. Set up both Wi-Fi profiles before the demo. Never place the hotspot password in the project files.

For the previously tested networks, the TurtleBot IPs were `10.30.137.176` and `192.168.1.104`; these are **examples, not guaranteed permanent addresses**.

## 2. Start the robot (SSH terminal)

Stop old Bringup and laptop SLAM before synchronizing the clock. On the laptop, run:

```bash
cd ~/ballmate_ws/web
bash run_robot.sh 192.168.1.104
```

The script synchronizes the robot clock and then starts Bringup over SSH using Domain 104, burger and LDS-02. It prompts for passwords, which are not stored. Use the correct robot IP. Standard DDS is used. Do not run a second Bringup instance.

Leave this terminal running. The camera normally starts **automatically** using the existing `ballmate-camera.service` on the Raspberry Pi.

## 3. Start the dashboard (Windows laptop → Ubuntu WSL terminal)

```bash
cd ~/ballmate_ws/web
bash start.sh
```

Open **http://localhost:8000** in the Windows browser. The laptop needs an existing ROS 2 Jazzy installation and `~/turtlebot3_ws` workspace; this ZIP contains the application, **not** a complete ROS installation.

## 4. Use the dashboard

- **Robot Control:** WASD or direction buttons; release to stop.
- **Camera & Vision:** check the live feed, adjust HSV / auto-calibrate the orange ball, and calibrate distance at 40 cm. ArUco uses `DICT_4X4_50` marker ID 0 (80 mm black square).
- **Find Ball / Find ArUco:** run autonomous local searches on a clear test area; keep STOP accessible.
- **Navigation → Start Mapping:** start Cartographer and RViz immediately, then **wait for Map data received**. Use **Auto Explore** if needed; click **Save Map** before stopping Mapping.
- **Navigation → Start Nav2:** Mapping must be stopped and a map must be saved. In RViz, set **2D Pose Estimate**, then **Nav2 Goal**.
- **STOP ALL:** stops laptop-side mapping/nav sessions and local robot movement; TurtleBot bringup stays running.

### If the map is blank or RViz says `Frame [map] does not exist`

RViz opens immediately, even before `/map` exists. The dashboard displays publisher counts and TF health from its running ROS node. Exploration remains disabled until a fresh map arrives.

On the **laptop's Ubuntu WSL terminal** (while Mapping is started):

```bash
cd ~/ballmate_ws/web
bash diagnose_mapping.sh
```

Check `/scan`, `/odom`, `/map`, the `odom → base_scan` transform, and `logs/mapping.log`. The script provides diagnostics; **it does not fabricate a `map → odom` transform**, which would invalidate SLAM.

### If Robot offline but SSH works

Verify matching ROS domain ID `104`, Wi-Fi, and Windows Hyper-V firewall permissions. On the existing configured Windows PC, allow both known robot IPs in an **Administrator PowerShell**:

```powershell
Set-NetFirewallHyperVRule -Name "BallMate-ROS-UDP" -RemoteAddresses "10.30.137.176","192.168.1.104"
```

Update the IP list if DHCP gives the robot a new address. The rule must already exist for this command to work; on a different laptop, configure a corresponding restricted WSL inbound UDP rule instead of disabling the firewall.

## Notes

- Source code, UI and comments are in English. ROS 2 uses DDS over the network; the dashboard uses local HTTP.
- The current obstacle avoidance is a research prototype. Test autonomous movements under supervision; stop immediately if the path becomes unsafe.
- Neither this archive nor its Wi-Fi instructions modify the TurtleBot firmware. Network profiles and the camera auto-start service live on the Raspberry Pi.

## Full virtual mission

See [FULL_CYCLE_TEST.md](FULL_CYCLE_TEST.md) for the complete test order, integration notes and new diagnostics. Use standard DDS. No real servo commands are sent.

## Camera network mode

See [CAMERA_NETWORK_TEST.md](CAMERA_NETWORK_TEST.md). JPEG-only by default; no automatic raw fallback.

## Camera worker (15 FPS target)

See [CAMERA_15FPS_TEST.md](CAMERA_15FPS_TEST.md). Set the existing camera service to 15 FPS once with `bash configure_camera.sh 192.168.1.104 15` while stopped. The helper backs up the script, changes only an explicit frame-rate argument and checks the service; otherwise stops or attempts rollback. The worker and browser output are decoupled from ROS callbacks.

## Native ROS camera update (latest)

See [CAMERA_ROS_FIX.md](CAMERA_ROS_FIX.md). Dedicated camera executor, standard sensor QoS, source-paced latest-frame worker, capture timestamp checks. Start normally with `bash start.sh`. The camera stays on ROS DDS, without an SSH video relay.
