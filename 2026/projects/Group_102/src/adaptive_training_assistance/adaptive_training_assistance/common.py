"""Small helpers shared by the nodes of this package."""

import time
from pathlib import Path
from urllib.request import urlretrieve

import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from rclpy.signals import SignalHandlerOptions

# Latched: a node that starts later still receives the last message.
LATCHED_QOS = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
# Camera frames and LiDAR scans: only the newest one matters.
SENSOR_QOS = QoSProfile(depth=1, reliability=ReliabilityPolicy.BEST_EFFORT)

IMAGE_TOPIC = "/image_raw/compressed"

# Something the camera takes for a person is first only a *possible* person:
# the robot turns and the camera tilts to look at it closer, without driving
# or talking. It becomes the person once seen without a break for
# PERSON_CONFIRM_SECONDS; only then the robot drives to it and says "Found
# you". Short false detections (a chair, a poster) are ignored this way.
PERSON_CONFIRM_SECONDS = 1.5
PERSON_GAP_SECONDS = 0.5  # A longer gap without a detection restarts the count.
PERSON_LOST_SECONDS = 2.0  # A confirmed person not seen this long is lost.
# A possible person not confirmed within this time is skipped for
# SKIP_SECONDS, so the search goes on instead of staring at it.
POSSIBLE_TIMEOUT_SECONDS = 4.0
SKIP_SECONDS = 5.0
# Seen again this soon after being lost (e.g. the robot drove back and the
# camera lost the person): taken back at once, without confirming again.
REFIND_SECONDS = 10.0


class PersonConfirmation:
    """Tells a confirmed person from a possible one (see the values above).

    Call seen() for every camera frame with a person. Used by robot_base,
    servo_tilt and training_logic, so all three decide alike."""

    def __init__(self):
        self.seen_since = None  # Start of the current unbroken detection.
        self.last_seen = None
        self.confirmed = False
        self.lost_at = None  # When a confirmed person was last lost.
        self.possible_since = None  # Start of the current possible person.
        self.skip_until = 0.0

    def seen(self, now):
        if now < self.skip_until:
            return  # Skipped: the search goes on.
        if self.last_seen is None or now - self.last_seen > PERSON_GAP_SECONDS:
            self.seen_since = now
        if (
            self.possible_since is not None
            and now - self.last_seen > PERSON_LOST_SECONDS
        ):
            self.possible_since = None  # The earlier possible person went away.
        self.last_seen = now
        if self.is_confirmed(now):
            return
        refound = self.lost_at is not None and now - self.lost_at <= REFIND_SECONDS
        if refound or now - self.seen_since >= PERSON_CONFIRM_SECONDS:
            self.confirmed = True
            self.possible_since = None
        elif self.possible_since is None:
            self.possible_since = now
        elif now - self.possible_since > POSSIBLE_TIMEOUT_SECONDS:
            self.skip_until = now + SKIP_SECONDS
            self.possible_since = None
            self.last_seen = None

    def is_confirmed(self, now):
        """A confirmed person stays confirmed until lost for PERSON_LOST_SECONDS."""
        if self.confirmed and now - self.last_seen > PERSON_LOST_SECONDS:
            self.confirmed = False
            self.lost_at = now
        return self.confirmed

    def is_possible(self, now):
        """Seen just now, but not confirmed (yet) and not skipped."""
        return (
            not self.is_confirmed(now)
            and now >= self.skip_until
            and self.last_seen is not None
            and now - self.last_seen <= PERSON_GAP_SECONDS
        )


MODEL_URL = "https://storage.googleapis.com/mediapipe-models/"
MODEL_DIR = Path.home() / ".cache" / "adaptive_training_assistant"


def mediapipe_model(url_path, logger):
    """Path of a MediaPipe model (MODEL_URL + url_path), downloaded the first time."""
    path = MODEL_DIR / url_path.rsplit("/", 1)[-1]
    if not path.is_file():
        logger.info(f"Downloading {path.name}...")
        MODEL_DIR.mkdir(parents=True, exist_ok=True)
        urlretrieve(MODEL_URL + url_path, path)
    return str(path)


class VideoClock:
    """Timestamps for MediaPipe VIDEO mode, which must strictly increase."""

    def __init__(self):
        self.start = time.monotonic()
        self.last_ms = -1

    def now_ms(self):
        self.last_ms = max(
            int((time.monotonic() - self.start) * 1000), self.last_ms + 1
        )
        return self.last_ms


def run(node_class, ros_handles_ctrl_c=True):
    """Spin the node until Ctrl+C, then clean up (False: robot_base can still send "stop")."""

    options = (
        SignalHandlerOptions.ALL if ros_handles_ctrl_c else SignalHandlerOptions.NO
    )
    rclpy.init(signal_handler_options=options)
    node = None
    try:
        node = node_class()
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        if node is not None:
            node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
