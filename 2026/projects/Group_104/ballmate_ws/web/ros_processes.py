"""Start/stop Cartographer and Nav2 on the LAPTOP (never on TurtleBot)."""

import os
import signal
import subprocess
import time
from threading import RLock
from pathlib import Path

from ament_index_python.packages import get_package_share_directory


ROOT = Path(__file__).resolve().parent
LOGS = ROOT / "logs"
LOGS.mkdir(exist_ok=True)
MAP = Path.home() / "turtlebot3_ws" / "map" / "ballmate_auto"
MAP.parent.mkdir(parents=True, exist_ok=True)

# Only software used by our mapping/navigation sessions on the laptop.
OLD_ROS_COMMANDS = (
    "ros2 launch turtlebot3_cartographer cartographer.launch.py",
    "ros2 launch turtlebot3_navigation2 navigation2.launch.py",
    "ros2 launch nav2_bringup bringup_launch.py",
    "/lib/cartographer_ros/cartographer_node",
    "/lib/cartographer_ros/cartographer_occupancy_grid_node",
    "/lib/nav2_",  # Only local Nav2 node executables
    "tb3_cartographer.rviz",
    "tb3_navigation2.rviz",
)


def local_ros_groups():
    """Find local process groups belonging to old Cartographer/Nav2 launches."""
    output = subprocess.check_output(["ps", "-eo", "pid=,pgid=,stat=,args="], text=True)
    groups = set()
    for line in output.splitlines():
        fields = line.strip().split(maxsplit=3)
        if len(fields) != 4:
            continue
        pid, pgid, state, command = fields
        if state.startswith("Z") or int(pid) == os.getpid():
            continue
        if any(fragment in command for fragment in OLD_ROS_COMMANDS):
            groups.add(int(pgid))
    # Never kill the shell/server's own process group.
    groups.discard(os.getpgrp())
    return groups


def group_alive(group):
    output = subprocess.check_output(["ps", "-eo", "pgid=,stat="], text=True)
    for line in output.splitlines():
        fields = line.strip().split()
        if len(fields) == 2 and int(fields[0]) == group and not fields[1].startswith("Z"):
            return True
    return False


def stop_group(group):
    """Stop a whole launch group, including child nodes, without leaving orphans."""
    if group == os.getpgrp():
        raise RuntimeError("Refusing to stop the dashboard process group")
    for sig, delay in ((signal.SIGINT, 3.0), (signal.SIGTERM, 2.0), (signal.SIGKILL, 1.0)):
        if not group_alive(group):
            return
        try:
            os.killpg(group, sig)
        except ProcessLookupError:
            return
        until = time.monotonic() + delay
        while time.monotonic() < until:
            if not group_alive(group):
                return
            time.sleep(0.2)
    if group_alive(group):
        raise RuntimeError(f"Process group {group} did not stop")


def clean_old_ros():
    """User-requested local cleanup. Never touches robot.launch.py on tbot."""
    for group in sorted(local_ros_groups()):
        stop_group(group)


class RosProcesses:
    def __init__(self):
        self.mapping = None
        self.navigation = None
        self.mapping_started = 0.0
        self.mapping_rviz = None
        self.mapping_rviz_launched = False
        self.rviz_error = None
        self._rviz_lock = RLock()

    @staticmethod
    def running(process):
        return process is not None and process.poll() is None

    def start(self, kind, command):
        """Start one ROS process in a distinct group and write its log."""
        log_path = LOGS / f"{kind}.log"
        # RViz/Qt is more predictable under WSLg with the X11 backend.
        env = os.environ.copy()
        env["QT_QPA_PLATFORM"] = "xcb"
        with log_path.open("w", encoding="utf-8") as log:
            log.write(f"Command: {command}\n")
            for key in ("ROS_DOMAIN_ID", "RMW_IMPLEMENTATION", "ROS_AUTOMATIC_DISCOVERY_RANGE", "ROS_STATIC_PEERS", "FASTDDS_BUILTIN_TRANSPORTS"):
                log.write(f"{key}={env.get(key, '<default>')}\n")
            log.flush()
            process = subprocess.Popen(command, stdout=log,
                                       stderr=subprocess.STDOUT, start_new_session=True, env=env)
        time.sleep(1.0)
        if process.poll() is not None:
            raise RuntimeError(f"{kind} failed to start. See {log_path}")
        setattr(self, kind, process)
        return process

    def stop(self, kind):
        process = getattr(self, kind)
        if process is not None:
            # Launch's PID is also its process group ID.
            stop_group(process.pid)
            setattr(self, kind, None)

    def require_no_old_sessions(self):
        # No ros2 node list: it has previously hung in this setup.
        groups = local_ros_groups()
        owned = {p.pid for p in (self.mapping, self.navigation, self.mapping_rviz)
                 if self.running(p)}
        if groups - owned:
            raise RuntimeError("Old Cartographer/Nav2 processes found. Click Stop All first.")

    def start_mapping(self):
        if self.running(self.mapping):
            return "Mapping is already running"
        if self.running(self.navigation):
            raise ValueError("Stop Navigation first")
        self.require_no_old_sessions()
        self.mapping_started = time.monotonic()
        self.mapping_rviz_launched = False
        self.rviz_error = None
        # Open RViz immediately, even if SLAM has not published a map yet.
        self.start("mapping", ["ros2", "launch", "turtlebot3_cartographer",
                               "cartographer.launch.py", "use_sim_time:=false",
                               "use_rviz:=false"])
        self.open_mapping_rviz()
        return "Cartographer started. RViz opens while SLAM builds its first map."

    def open_mapping_rviz(self):
        """Open RViz once per SLAM session, independently of map readiness."""
        with self._rviz_lock:
            if (not self.running(self.mapping) or self.mapping_rviz_launched):
                return
            self.mapping_rviz_launched = True
            try:
                config = (Path(get_package_share_directory("turtlebot3_cartographer"))
                          / "rviz" / "tb3_cartographer.rviz")
                self.start("mapping_rviz", ["rviz2", "-d", str(config)])
            except (OSError, RuntimeError, LookupError) as exc:
                self.rviz_error = str(exc)

    def stop_mapping(self):
        # RViz has its own process group.
        with self._rviz_lock:
            self.stop("mapping_rviz")
            self.stop("mapping")
            self.mapping_rviz_launched = False
            self.rviz_error = None
        return "Mapping stopped"

    def save_map(self):
        if not self.running(self.mapping):
            raise ValueError("Start Mapping first")
        began = time.time()
        try:
            result = subprocess.run(
                ["ros2", "run", "nav2_map_server", "map_saver_cli", "-f", str(MAP)],
                capture_output=True, text=True, timeout=45
            )
        except subprocess.TimeoutExpired as exc:
            raise RuntimeError("Map saving timed out") from exc
        yaml = MAP.with_suffix(".yaml")
        if result.returncode or not yaml.exists() or yaml.stat().st_mtime < began - 1:
            detail = (result.stderr or result.stdout)[-400:]
            raise RuntimeError(f"Cannot save map: {detail}")
        return f"Map saved: {yaml}"

    def clear_map(self):
        # Clear is ONLY clear. It never opens an RViz or starts SLAM.
        self.stop_all()
        for suffix in (".yaml", ".pgm", ".png"):
            MAP.with_suffix(suffix).unlink(missing_ok=True)
        return "Saved map deleted. Press Start Mapping for a new map."

    def start_navigation(self):
        if self.running(self.navigation):
            return "Nav2 is already running"
        if self.running(self.mapping):
            raise ValueError("Stop Mapping first")
        if not MAP.with_suffix(".yaml").exists():
            raise ValueError("Save a map first")
        self.require_no_old_sessions()

        # Official TurtleBot3 launch opens Nav2 and its own RViz together.
        self.start("navigation", ["ros2", "launch", "turtlebot3_navigation2",
                                  "navigation2.launch.py",
                                  f"map:={MAP.with_suffix('.yaml')}"])
        return "Nav2 started. RViz opens automatically; set 2D Pose Estimate."

    def stop_navigation(self):
        self.stop("navigation")
        return "Navigation stopped"

    def stop_all(self):
        # No new ROS sessions are started here.
        for kind in ("navigation",):
            self.stop(kind)
        self.stop_mapping()
        # Also clean old sessions from previous crashed versions.
        clean_old_ros()
        return "Mapping, Nav2 and their RViz windows stopped"

    def status(self):
        return {
            "mapping_rviz": self.running(self.mapping_rviz),
            "mapping_wait_s": (round(time.monotonic() - self.mapping_started)
                               if self.running(self.mapping) else 0),
            "rviz_error": self.rviz_error,
            "mapping": self.running(self.mapping),
            "navigation": self.running(self.navigation),
            "mapping_failed": self.mapping is not None and not self.running(self.mapping),
            "navigation_failed": self.navigation is not None and not self.running(self.navigation),
            "map_saved": MAP.with_suffix(".yaml").exists(),
            "old_processes": bool(local_ros_groups() - {
                p.pid for p in (self.mapping, self.navigation, self.mapping_rviz)
                if self.running(p)
            }),
        }
