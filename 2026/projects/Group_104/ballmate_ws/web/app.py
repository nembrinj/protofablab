"""BallMate API: one endpoint for each Start/Stop button."""

import asyncio
import csv
import os
import time
from datetime import datetime
from contextlib import asynccontextmanager
from pathlib import Path
from threading import Lock, Thread

from rclpy.executors import MultiThreadedExecutor, SingleThreadedExecutor

import rclpy
from fastapi import FastAPI, HTTPException
from fastapi.responses import FileResponse, Response, StreamingResponse
from fastapi.staticfiles import StaticFiles
from pydantic import BaseModel, Field

from robot import Robot
from camera import Camera
from ros_processes import RosProcesses

ROOT = Path(__file__).resolve().parent
processes = RosProcesses()
lock = Lock()
robot = None
camera = None


@asynccontextmanager
async def lifespan(app):
    global robot, camera
    rclpy.init()
    robot = Robot()
    camera = Camera()
    robot.set_camera(camera)

    # Give video reception its own ROS executor; navigation cannot fill its queue.
    # Keep the shared camera API in this process (no extra IPC or ROS publishers).
    executor = MultiThreadedExecutor(num_threads=2)
    executor.add_node(robot)
    camera_executor = SingleThreadedExecutor()
    camera_executor.add_node(camera)
    spin_thread = Thread(target=executor.spin, name='robot-ros', daemon=True)
    camera_thread = Thread(target=camera_executor.spin, name='camera-ros', daemon=True)
    spin_thread.start()
    camera_thread.start()
    try:
        yield
    finally:
        robot.stop()
        camera.stop_observation()
        processes.stop_all()
        executor.shutdown(timeout_sec=2)
        camera_executor.shutdown(timeout_sec=2)
        spin_thread.join(timeout=2)
        camera_thread.join(timeout=2)
        robot.destroy_node()
        camera.close()
        camera.destroy_node()
        rclpy.shutdown()


app = FastAPI(lifespan=lifespan)
app.mount("/static", StaticFiles(directory=ROOT / "static"), name="static")


@app.get("/")
def home():
    return FileResponse(ROOT / "static" / "index.html", headers={"Cache-Control": "no-store"})


@app.get("/favicon.ico")
def favicon():
    return Response(status_code=204)


@app.get("/api/status")
def status():
    state = robot.status(include_health=True)
    state.update(processes.status())
    state["vision"] = camera.status()
    state['accuracy_tests_saved'] = (ROOT / 'logs' / 'marker_accuracy_tests.csv').is_file()
    state.update({"ros": os.getenv("ROS_DISTRO", "Unknown"),
                  "domain": os.getenv("ROS_DOMAIN_ID", "Unknown")})
    # Fresh data must be published after the current Cartographer started.
    state["map_ready"] = (state["mapping"]
                          and state["map_time"] > processes.mapping_started + 0.2
                          and state['ros_health']['map_age_s'] is not None
                          and state['ros_health']['map_age_s'] < 8)
    del state["map_time"]
    state["mission"]["active_session"] = (state["mapping"] and
        state["mission"]["session"] == processes.mapping_started)
    if state["mapping"] and not state["map_ready"] and state["mapping_wait_s"] > 18:
        h = state["ros_health"]
        age = h['map_age_s']
        age_text = 'never received' if age is None else f'{age:.1f}s old'
        state["mapping_issue"] = (
            f"No fresh map ({age_text}; accepted={h['map_received']}, rejected={h['map_rejected']}). "
            f"Publishers: scan={h['publishers']['/scan']}, "
            f"odom={h['publishers']['/odom']}, map={h['publishers']['/map']}. "
            f"TF odom to base_scan: {h['laser_tf']}. "
            "See RViz, logs/mapping.log and bash diagnose_mapping.sh."
        )
    else:
        state["mapping_issue"] = None
    return state


async def video_frames():
    """Send each new annotated JPEG once; never block the HTTP event loop."""
    previous = None
    while True:
        frame = camera.frame()
        if frame is not None and frame is not previous:
            previous = frame
            yield (b"--frame\r\nContent-Type: image/jpeg\r\n\r\n"
                   + frame + b"\r\n")
        await asyncio.sleep(0.015)


@app.get("/api/video")
def video():
    return StreamingResponse(video_frames(), media_type="multipart/x-mixed-replace; boundary=frame",
                             headers={"Cache-Control": "no-store"})


def action(function):
    try:
        with lock:
            return {"message": function()}
    except ValueError as exc:
        raise HTTPException(400, str(exc)) from exc
    except (RuntimeError, OSError) as exc:
        raise HTTPException(500, str(exc)) from exc


@app.post("/api/start-mapping")
def start_mapping():
    def task():
        if not robot.sensors_ok():
            raise ValueError("LiDAR and odometry are not ready")
        if robot.status()["mode"] != "idle":
            raise ValueError("Stop robot movement first")
        return processes.start_mapping()
    return action(task)


@app.post("/api/stop-mapping")
def stop_mapping():
    def task():
        robot.stop()
        return processes.stop_mapping()
    return action(task)


@app.post("/api/start-explore")
def start_explore():
    def task():
        if not processes.running(processes.mapping):
            raise ValueError("Start Mapping first")
        if processes.running(processes.navigation):
            raise ValueError("Stop Navigation first")
        if camera.monitor.status()['recording']:
            raise ValueError('Stop exercise recording before exploring')
        if processes.status()["old_processes"]:
            raise ValueError("Old ROS processes found. Click Stop All")
        if not status()["map_ready"]:
            raise ValueError("Wait until the map is being published")
        with robot.lock:
            if any(robot.count_publishers(topic)!=1 for topic in ('/map','/odom','/scan','/cmd_vel')):
                raise ValueError('Expected one /map, /odom, /scan and /cmd_vel publisher. Check ROS diagnostics.')
            if robot.mission.session == processes.mapping_started:
                if robot.mode != "idle" or not robot.sensors_ok():
                    raise ValueError("Robot must be idle with fresh sensors")
                robot.mission.prepare_explore(processes.mapping_started)
            robot.start_explore()
        return "Exploration started (maximum 5 minutes)"
    return action(task)


@app.post("/api/heartbeat")
def heartbeat():
    robot.heartbeat()
    return {"ok": True}


@app.post("/api/stop-robot")
def stop_robot():
    # Do not wait for a slow map-saving request before stopping movement.
    if processes.running(processes.navigation):
        raise HTTPException(400, "Nav2 is active. Use Stop Navigation or Stop All")
    robot.stop()
    camera.stop_observation()
    return {"message": "Robot stopped"}


@app.post("/api/manual/{direction}")
def manual(direction: str):
    def task():
        if processes.running(processes.navigation):
            raise ValueError("Stop Navigation before manual driving")
        if camera.monitor.status()['recording']:
            raise ValueError('Stop observation before driving manually')
        robot.manual(direction)
        return "Moving"
    return action(task)


@app.post("/api/save-map")
def save_map():
    def task():
        robot.stop()
        if not status()["map_ready"]:
            raise ValueError("Wait for a fresh map first")
        return processes.save_map()
    return action(task)


@app.post("/api/clear-map")
def clear_map():
    def task():
        robot.stop()
        return processes.clear_map()
    return action(task)


@app.post("/api/start-navigation")
def start_navigation():
    def task():
        if robot.status()["mode"] != "idle":
            raise ValueError("Stop robot movement first")
        if camera.monitor.status()['recording']:
            raise ValueError('Stop observation before Nav2')
        return processes.start_navigation()
    return action(task)


@app.post("/api/stop-navigation")
def stop_navigation():
    def task():
        result = processes.stop_navigation()
        robot.stop()
        return result
    return action(task)


@app.post("/api/stop-all")
def stop_all():
    # Stop the wheels immediately, even if an unrelated API operation is busy.
    robot.stop()
    camera.stop_observation()
    return action(processes.stop_all)


@app.post("/api/calibrate/{target}")
def calibrate(target: str):
    def task():
        if robot.status()["mode"] != "idle":
            raise ValueError("Stop the robot before calibration")
        if target not in ("ball", "marker"):
            raise ValueError("Choose ball or marker")
        return camera.calibrate(target)
    return action(task)


class HSVSettings(BaseModel):
    h_min: int = Field(ge=0, le=179)
    h_max: int = Field(ge=0, le=179)
    s_min: int = Field(ge=0, le=255)
    v_min: int = Field(ge=0, le=255)


@app.post("/api/vision-settings")
def vision_settings(settings: HSVSettings):
    def task():
        if robot.status()["mode"] != "idle":
            raise ValueError("Stop robot movement before changing color range")
        return camera.update_hsv({
            "h_min": settings.h_min, "h_max": settings.h_max,
            "s_min": settings.s_min, "v_min": settings.v_min
        })
    return action(task)


@app.post("/api/vision-mask/{enabled}")
def vision_mask(enabled: bool):
    return action(lambda: camera.set_mask_preview(enabled))


class BallPoint(BaseModel):
    x: int | None = Field(default=None, ge=0)
    y: int | None = Field(default=None, ge=0)


@app.post('/api/auto-calibrate-color')
def auto_calibrate_color(point: BallPoint):
    def task():
        if robot.status()['mode'] != 'idle':
            raise ValueError('Stop the robot before calibrating color')
        return camera.calibrate_color(point.x, point.y)
    return action(task)


@app.post('/api/auto-color/{enabled}')
def auto_color(enabled: bool):
    return action(lambda: camera.set_auto_adjust(enabled))


@app.post('/api/robot-sounds/{enabled}')
def robot_sounds(enabled: bool):
    return action(lambda: robot.set_sounds(enabled))


@app.post('/api/test-beep')
def test_beep():
    return action(robot.test_sound)


def require_local_control():
    if camera.monitor.status()['recording']:
        raise ValueError('Stop exercise observation before driving')
    if processes.running(processes.navigation):
        raise ValueError('Stop Nav2 before autonomous local movement')
    if processes.status()['old_processes']:
        raise ValueError('Old ROS processes found. Press STOP ALL')


@app.post('/api/start-ball-search')
def start_ball_search():
    def task():
        require_local_control()
        return robot.start_ball_search()
    return action(task)


@app.post('/api/start-marker-search/{marker_id}')
@app.post('/api/start-marker-search/{marker_id}/{orientation}')
def start_marker_search(marker_id: int, orientation: str = 'parallel'):
    def task():
        require_local_control()
        return robot.start_marker_search(marker_id, orientation)
    return action(task)


@app.post('/api/remember-user')
def remember_user():
    if processes.running(processes.navigation):
        raise HTTPException(400, 'Stop Nav2 before remembering user position')
    return action(robot.remember_user)


@app.post('/api/return-user')
def return_user():
    def task():
        require_local_control()
        return robot.start_return_user()
    return action(task)


@app.post('/api/start-observation')
def start_observation():
    def task():
        if robot.status()['mode'] != 'idle' or processes.running(processes.navigation):
            raise ValueError('Stop robot and Nav2 before observing exercises')
        return camera.start_observation()
    return action(task)


@app.post('/api/stop-observation')
def stop_observation():
    return action(camera.stop_observation)


@app.get('/api/observation-csv')
def observation_csv():
    state = camera.monitor.status()
    if state['recording'] or state['file'] is None:
        raise HTTPException(400, 'Stop observation first to download CSV')
    file = ROOT / 'logs' / state['file']
    if not file.is_file():
        raise HTTPException(404, 'No saved observation file')
    return FileResponse(file, media_type='text/csv', filename=file.name)


class AccuracyTest(BaseModel):
    left_cm: float = Field(ge=-100, le=100)
    front_cm: float = Field(ge=10, le=300)
    angle_deg: float = Field(ge=0, le=180)


@app.post('/api/accuracy-test')
def accuracy_test(data: AccuracyTest):
    """Save independent ruler measurements, NOT just robot estimates."""
    def task():
        if robot.status()['mode'] != 'idle':
            raise ValueError('Stop robot before measuring alignment')
        target = ROOT / 'logs' / 'marker_accuracy_tests.csv'
        target.parent.mkdir(exist_ok=True)
        is_new = not target.exists() or target.stat().st_size == 0
        estimate = robot.status().get('marker_accuracy') or {}
        with target.open('a', newline='', encoding='utf-8') as f:
            writer = csv.writer(f)
            if is_new:
                writer.writerow(['time', 'left_cm_measured', 'distance_cm_measured',
                                 'angle_deg_measured', 'left_error_cm', 'distance_error_cm',
                                 'camera_left_error_cm', 'camera_distance_error_cm'])
            writer.writerow([datetime.now().isoformat(timespec='seconds'),
                             data.left_cm, data.front_cm, data.angle_deg,
                             round(data.left_cm - 20, 1), round(data.front_cm - 65, 1),
                             estimate.get('lateral_error_cm', ''),
                             estimate.get('standoff_error_cm', '')])
        return f'Accuracy test saved: side error {data.left_cm - 20:+.1f} cm, distance error {data.front_cm - 65:+.1f} cm'
    return action(task)


@app.get('/api/accuracy-tests-csv')
def accuracy_tests_csv():
    file = ROOT / 'logs' / 'marker_accuracy_tests.csv'
    if not file.is_file():
        raise HTTPException(404, 'No recorded accuracy tests')
    return FileResponse(file, media_type='text/csv', filename=file.name)


# Mission prototype: small API hooks, no additional velocity publisher.
@app.post('/api/mission/start')
def mission_start():
    def task():
        require_local_control()
        with robot.lock:
            if robot.mode != 'idle' or not robot.sensors_ok():
                raise ValueError('Robot must be idle with fresh sensors')
            initial = (robot.x, robot.y, robot.yaw)
            robot.mission.reset()
        # Stop known local sessions before starting SLAM; keep saved maps.
        processes.stop_all()
        with robot.lock:
            robot.map_time = 0.0
            robot.map_received = robot.map_rejected = 0
            robot.mission.map_msg = None
            robot.mission.grid_msg = None
            robot.mission.grid = None
            # Keep latched /tf_static data; fresh /map and TF timestamps gate the new session.
        processes.start_mapping()
        with robot.lock:
            robot.mission.begin(initial, processes.mapping_started)
        return 'User start saved; SLAM and RViz starting. Wait for a fresh map, then explore.'
    return action(task)


def require_mission_map():
    require_local_control()
    if not processes.running(processes.mapping):
        raise ValueError('Keep Mapping running during the mission')
    if robot.mode != 'idle' or not robot.sensors_ok():
        raise ValueError('Stop movement and check sensors first')
    if robot.mission.session != processes.mapping_started:
        raise ValueError('Start a new mission first')
    if any(robot.count_publishers(topic)!=1 for topic in ('/map','/odom','/scan','/cmd_vel')):
        raise ValueError('Expected one /map, /odom, /scan and /cmd_vel publisher. Check ROS diagnostics.')


@app.post('/api/mission/plan')
def mission_plan():
    def task():
        with robot.lock:
            require_mission_map()
            return robot.mission.plan(processes.mapping_started)
    return action(task)


@app.post('/api/mission/drive')
def mission_drive():
    def task():
        with robot.lock:
            require_mission_map()
            return robot.mission.start_drive(processes.mapping_started)
    return action(task)


@app.post('/api/mission/{step}')
def mission_step(step: str):
    # Keep the existing control lock and reject unrecognized actions.
    allowed = {'deploy': 'deploy', 'observe': 'observe', 'return-goal': 'return_goal',
               'return-user': 'return_user', 'record': 'record', 'find-ball': 'find_ball',
               'collect': 'collect', 'auto-setup': 'auto_setup', 'auto-retrieve': 'auto_retrieve'}
    def task():
        with robot.lock:
            if step not in allowed:
                raise ValueError('Unknown mission step')
            if step in ('find-ball','auto-retrieve') and robot.mode == 'idle':
                camera.stop_observation()
            require_mission_map()
            return getattr(robot.mission, allowed[step])(processes.mapping_started)
    return action(task)
