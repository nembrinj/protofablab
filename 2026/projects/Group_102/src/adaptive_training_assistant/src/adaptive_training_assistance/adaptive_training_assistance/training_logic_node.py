#!/usr/bin/env python3
"""The training session flow, and the short spoken-style feedback for it.

WAITING --Start on the dashboard--> SEARCHING -> CENTERING -> READY --start gesture--> IN_PROGRESS
    --stop gesture, TARGET_REPETITIONS or a heart-rate break--> FINISHED (one set done)
    -> back to READY/... for the next set; after the last set -> WAITING

A session is the whole training. The user presses Start on the dashboard
(True on /training/enable) to begin it, then it runs SETS sets of the
exercise. The user starts each set with a thumbs up and ends it with a thumbs
down (or it ends at the target or with a heart-rate break). Stop on the
dashboard ends the whole session; Start again begins a new one from set 1.
While WAITING the robot and the camera servo stay still. The trainer can
change the limits at any time (/training/settings).
/training/set carries the set, e.g. "2/3".

During the exercise the heart rate (/heart_rate) is compared with the user's
previous responses to this exercise (see "User and exercise history"):
  - at 50% of the target repetitions: did it rise too little, normally or
    too much? Too little ends the exercise with a break; too much only
    warns the user, who can stop with a thumbs down.
  - at any time: above the maximum expected heart rate warns the user once
    (the exercise goes on).

Feedback levels: Training Logic decides which message fits each moment and
gives it an importance; the user's FEEDBACK_LEVEL decides whether it is spoken:

  importance   level 1 (detailed)  level 2 (moderate)  level 3 (minimal)
  SAFETY              yes                 yes                 yes   (never disabled)
  ESSENTIAL           yes                 yes                 yes
  MILESTONE           yes                 yes                 -
  DETAIL              yes                 -                   -

/training/status carries the state name. /training/feedback carries the
spoken sentences, so a speaker node can read every message aloud.

The trainer can change the target repetitions, the maximum heart rate and
the feedback level from the Node-RED dashboard: they arrive as JSON on
/training/settings, e.g. {"target_repetitions": 12, "max_heart_rate": 140,
"feedback_level": 2}. A new target applies from the next exercise.
"""

from __future__ import annotations

import json
import time

import rclpy
from adaptive_training_assistant_msgs.msg import PersonPosition
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile
from std_msgs.msg import Bool, Float32, Int32, String

# Latched value: a node that starts later still receives the last message.
LATCHED_QOS = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)

# --- User and exercise history (predefined for the prototype) -------------
# Later these come from each user's previous sessions of each exercise, e.g.
# also the heart-rate changes seen before and the recovery after exercise.
# These are only the start values: the trainer sets all of them from the
# dashboard (/training/settings).
TARGET_REPETITIONS = 10  # Maximum effort expected from the user for this exercise.
SETS = 3  # Sets in one session.
SLOW_RISE_AT_HALF = 5.0  # Less than this at 50%: the body is not responding.
FAST_RISE_AT_HALF = 30.0  # More than this at 50%: rising faster than usual.
MAX_EXPECTED_HEART_RATE = 150.0  # Never expected above this during the exercise.
START_BELOW_HEART_RATE = 100.0  # A set starts only below this (rested enough).
# How much the robot talks: 1 = detailed, 2 = moderate, 3 = minimal.
FEEDBACK_LEVEL = 1

HEART_RATE_TIMEOUT_SECONDS = 5.0  # Older readings are ignored (sensor not sending).

PERSON_LOST_GRACE_SECONDS = 2.0  # Same grace as the robot before searching again.
FINISHED_HOLD_SECONDS = 5.0  # Show the result before asking for a new start.

# Importance of a feedback message, and which levels speak it.
SAFETY = "SAFETY"  # Health-related: spoken at every level, can never be turned off.
ESSENTIAL = "ESSENTIAL"  # Start, end, instructions the user needs.
MILESTONE = "MILESTONE"  # Important progress, e.g. halfway.
DETAIL = "DETAIL"  # Encouragement and updates on every repetition.
SPOKEN_AT_LEVEL = {
    1: {SAFETY, ESSENTIAL, MILESTONE, DETAIL},
    2: {SAFETY, ESSENTIAL, MILESTONE},
    3: {SAFETY, ESSENTIAL},
}

WAITING = "WAITING"  # Until the user presses Start on the dashboard.
SEARCHING = "SEARCHING"
CENTERING = "CENTERING"
READY = "READY"
IN_PROGRESS = "IN_PROGRESS"
FINISHED = "FINISHED"

# Added to a high heart-rate warning: the exercise goes on, the user decides.
BE_CAREFUL = "Be careful. Thumbs down to stop."

# The exercise (counted by exercise_counter) and a short spoken description.
EXERCISE_NAME = "Arm raises"
EXERCISE_DESCRIPTION = "Raise both arms above your shoulders, then lower them."

SESSION_COMPLETE = "Session complete. Well done!"

FEEDBACK = {
    WAITING: "Press Start when you are ready.",
    SEARCHING: "Looking for you.",
    CENTERING: "Centering.",
    READY: f"Ready for {EXERCISE_NAME.lower()}. Thumbs up to start.",
    IN_PROGRESS: f"Go! {EXERCISE_DESCRIPTION} Thumbs down to stop.",
}


def spoken_duration(seconds: float) -> str:
    minutes, secs = divmod(max(0, round(seconds)), 60)
    parts = []
    if minutes:
        parts.append(f"{minutes} minute{'s' if minutes != 1 else ''}")
    if secs or not minutes:
        parts.append(f"{secs} second{'s' if secs != 1 else ''}")
    return " ".join(parts)


def summary(repetitions: int, seconds: float) -> str:
    text = (
        f"You did {repetitions} repetition{'s' if repetitions != 1 else ''} "
        f"in {spoken_duration(seconds)}"
    )
    return text + "."


class TrainingLogicNode(Node):
    def __init__(self) -> None:
        super().__init__("training_logic")

        self.state = None
        self.wait_message = None  # Said on entering WAITING (None = the default).
        self.session_on = False  # Start/Stop from the dashboard (/training/enable).
        self.session_sets = SETS  # Sets of the running session.
        self.current_set = 0  # Set in progress, or the next one (1 = first).
        self.person_ready = False
        self.last_seen = None  # Last time a person was detected.
        self.repetitions = 0
        self.started_at = None
        self.finished_at = None
        self.heart_rate = None  # Latest /heart_rate reading (bpm).
        self.heart_rate_time = None
        self.start_heart_rate = None  # Heart rate when the exercise started.
        self.half_checked = False
        self.high_warned = False  # Warned about a very high heart rate already.
        # Set by the trainer on the dashboard (/training/settings).
        self.target_repetitions = TARGET_REPETITIONS
        self.sets = SETS
        self.max_heart_rate = MAX_EXPECTED_HEART_RATE
        self.start_below = START_BELOW_HEART_RATE
        self.feedback_level = FEEDBACK_LEVEL
        self.slow_rise = SLOW_RISE_AT_HALF
        self.fast_rise = FAST_RISE_AT_HALF
        self.session_target = TARGET_REPETITIONS  # Target of the running exercise.

        self.feedback_pub = self.create_publisher(String, "/training/feedback", 10)
        # Latched so a node that starts later still learns the current state.
        self.status_pub = self.create_publisher(String, "/training/status", LATCHED_QOS)
        self.exercise_enable_pub = self.create_publisher(Bool, "/exercise/enable", 10)
        # Latched: which set, e.g. "2/3" ("0/3" when no session runs).
        self.set_pub = self.create_publisher(String, "/training/set", LATCHED_QOS)
        # Latched, so the dashboard can show the level even if it starts later.
        self.feedback_level_pub = self.create_publisher(
            Int32, "/training/feedback_level", LATCHED_QOS
        )

        self.create_subscription(
            PersonPosition, "/person/position", self.position_callback, 10
        )
        self.create_subscription(
            Bool, "/person/ready", self.ready_callback, LATCHED_QOS
        )
        self.create_subscription(String, "/gesture", self.gesture_callback, 10)
        self.create_subscription(
            String, "/exercise/rep_event", self.rep_event_callback, 10
        )
        self.create_subscription(Float32, "/heart_rate", self.heart_rate_callback, 10)
        self.create_subscription(
            String, "/training/settings", self.settings_callback, LATCHED_QOS
        )
        self.create_subscription(
            Bool, "/training/enable", self.enable_callback, LATCHED_QOS
        )
        self.create_timer(0.1, self.update_positioning_state)

        self.exercise_enable_pub.publish(Bool(data=False))
        self.feedback_level_pub.publish(Int32(data=self.feedback_level))
        self.publish_set()
        self.set_state(WAITING)

    # --- Publishing -------------------------------------------------------

    def say(self, text: str, importance: str = ESSENTIAL) -> None:
        """Speak `text` if the user's feedback level includes its importance.
        Safety messages are always spoken."""
        if importance != SAFETY and importance not in SPOKEN_AT_LEVEL[self.feedback_level]:
            self.get_logger().info(f"Not spoken at level {self.feedback_level}: {text}")
            return
        self.feedback_pub.publish(String(data=text))
        self.get_logger().info(f"Feedback: {text}")

    def set_state(
        self, state: str, feedback: str | None = None, importance: str = ESSENTIAL
    ) -> None:
        if state == self.state:
            return
        self.state = state
        self.status_pub.publish(String(data=state))
        self.say(feedback or self.state_feedback(state), importance)

    def state_feedback(self, state: str) -> str:
        """What to say when entering `state`; READY and IN_PROGRESS name the set."""
        sets = self.session_sets
        if state == READY:
            if self.current_set <= 1:
                text = f"Ready for {EXERCISE_NAME.lower()}"
                return text + (f", set 1 of {sets}." if sets > 1 else ".") + " Thumbs up to start."
            return f"Ready for set {self.current_set} of {sets}. Thumbs up to start."
        if state == IN_PROGRESS:
            if self.current_set <= 1:
                return f"Go! {EXERCISE_DESCRIPTION} Thumbs down to stop."
            return "Go! Thumbs down to stop."
        return FEEDBACK[state]

    def publish_set(self) -> None:
        self.set_pub.publish(String(data=f"{self.current_set}/{self.session_sets}"))

    # --- Inputs -----------------------------------------------------------

    def position_callback(self, msg: PersonPosition) -> None:
        if msg.person_detected:
            self.last_seen = time.monotonic()

    def enable_callback(self, msg: Bool) -> None:
        """Start/Stop pressed by the user on the dashboard: start a new session from
        set 1, or stop the whole session."""
        if msg.data:
            if self.session_on:
                return  # Already running.
            self.session_on = True
            self.wait_message = None
            self.session_sets = self.sets
            self.current_set = 1
            self.get_logger().info(f"Session started: {self.session_sets} sets")
        else:
            if not self.session_on:
                return
            self.session_on = False
            self.wait_message = None
            self.get_logger().info("Session stopped")
            if self.state == IN_PROGRESS:
                self.finish_exercise("Stopped.")
            self.current_set = 0
        self.publish_set()

    def ready_callback(self, msg: Bool) -> None:
        self.person_ready = bool(msg.data)

    def gesture_callback(self, msg: String) -> None:
        if msg.data == "start" and self.state == READY:
            # Start only when rested: otherwise the middle-of-set rise would
            # look too small and end the set with a break for the wrong reason.
            heart_rate = self.current_heart_rate()
            if heart_rate is not None and heart_rate > self.start_below:
                self.say(
                    f"Heart rate {round(heart_rate)}. Rest a bit more, then thumbs up.",
                    SAFETY,
                )
                return
            self.start_exercise()
        elif msg.data == "stop" and self.state == IN_PROGRESS:
            self.finish_exercise("Stopped.")

    def heart_rate_callback(self, msg: Float32) -> None:
        self.heart_rate = float(msg.data)
        self.heart_rate_time = time.monotonic()
        # Safety at any time during the exercise: warn once, the user decides.
        if (
            self.state == IN_PROGRESS
            and not self.high_warned
            and self.heart_rate > self.max_heart_rate
        ):
            self.high_warned = True
            self.say(f"Heart rate very high. {BE_CAREFUL}", SAFETY)

    def settings_callback(self, msg: String) -> None:
        """Trainer settings from the dashboard (JSON); invalid values are ignored."""
        try:
            settings = json.loads(msg.data)
        except ValueError:
            self.get_logger().warning(f"Ignoring invalid settings: {msg.data}")
            return
        target = settings.get("target_repetitions")
        if isinstance(target, (int, float)) and 1 <= target <= 100:
            self.target_repetitions = int(target)
        sets = settings.get("sets")
        if isinstance(sets, (int, float)) and 1 <= sets <= 10:
            self.sets = int(sets)  # Applies from the next session.
            if not self.session_on:
                self.session_sets = self.sets
                self.publish_set()
        max_hr = settings.get("max_heart_rate")
        if isinstance(max_hr, (int, float)) and 80 <= max_hr <= 220:
            self.max_heart_rate = float(max_hr)
        start_below = settings.get("start_below_heart_rate")
        if isinstance(start_below, (int, float)) and 60 <= start_below <= 200:
            self.start_below = float(start_below)
        for key, name in (("slow_rise_at_half", "slow_rise"),
                          ("fast_rise_at_half", "fast_rise")):
            value = settings.get(key)
            if isinstance(value, (int, float)) and 0 <= value <= 80:
                setattr(self, name, float(value))
        level = settings.get("feedback_level")
        if level in SPOKEN_AT_LEVEL:
            self.feedback_level = int(level)
            self.feedback_level_pub.publish(Int32(data=self.feedback_level))
        self.get_logger().info(
            f"Trainer settings: {self.sets} sets of {self.target_repetitions} repetitions, "
            f"start below {self.start_below:.0f} bpm, "
            f"max heart rate {self.max_heart_rate:.0f} bpm, feedback level {self.feedback_level}, "
            f"halfway rise {self.slow_rise:.0f}-{self.fast_rise:.0f} bpm"
        )

    def current_heart_rate(self) -> float | None:
        """The latest heart rate, or None if the sensor has not sent one recently."""
        if self.heart_rate_time is None:
            return None
        if time.monotonic() - self.heart_rate_time > HEART_RATE_TIMEOUT_SECONDS:
            return None
        return self.heart_rate

    def rep_event_callback(self, msg: String) -> None:
        if self.state != IN_PROGRESS:
            return
        try:
            self.repetitions = int(json.loads(msg.data)["repetitions"])
        except (ValueError, KeyError, TypeError) as exc:
            self.get_logger().warning(f"Ignoring invalid rep event: {exc}")
            return
        if self.repetitions >= self.session_target:
            self.finish_exercise("Target reached!")
            return
        if not self.half_checked and self.repetitions >= self.session_target // 2:
            self.half_checked = True
            self.check_heart_rate_at_half()
            return
        self.say_progress()

    def say_progress(self) -> None:
        """Encouragement and updates after a normal repetition (level 1 only)."""
        heart_rate = self.current_heart_rate()
        if self.repetitions == 1:
            text = "Good start!"
        elif self.repetitions % 3 == 0 and heart_rate is not None:
            text = f"Heart rate {round(heart_rate)}."
        else:
            text = f"{self.repetitions} of {self.session_target}."
        self.say(text, DETAIL)

    # --- Heart rate ---------------------------------------------------------

    def check_heart_rate_at_half(self) -> None:
        """At 50% of the reps, compare the heart-rate rise since the start of the
        set with the trainer's limits (too low: break, too fast: warning)."""
        remaining = self.session_target - self.repetitions
        keep_going = f"Halfway! {remaining} to go."
        heart_rate = self.current_heart_rate()
        if heart_rate is None or self.start_heart_rate is None:
            self.get_logger().warning("No heart-rate data: skipping the halfway check.")
            self.say(keep_going, MILESTONE)
            return
        rise = heart_rate - self.start_heart_rate
        self.get_logger().info(
            f"Halfway: heart rate {self.start_heart_rate:.0f} -> {heart_rate:.0f} bpm "
            f"(rise {rise:+.0f}; break below +{self.slow_rise:.0f}, warning above +{self.fast_rise:.0f})"
        )
        if rise < self.slow_rise:
            self.take_break("Heart rate not rising. Take a short break.")
        elif rise > self.fast_rise:
            # Warn, but let the user decide whether to stop.
            self.say(f"Heart rate rising fast. {BE_CAREFUL}", SAFETY)
        elif self.high_warned:  # Already warned: no "doing great" now.
            self.say(keep_going, MILESTONE)
        else:
            self.say(f"Great work! {keep_going}", MILESTONE)

    def take_break(self, message: str) -> None:
        """End the exercise because of the heart rate (always spoken)."""
        self.finish_exercise(message, SAFETY)

    # --- Flow -------------------------------------------------------------

    def update_positioning_state(self) -> None:
        """Before and after an exercise, follow what the robot is doing."""
        now = time.monotonic()
        if self.state == IN_PROGRESS:
            return
        if self.state == FINISHED and now - self.finished_at < FINISHED_HOLD_SECONDS:
            return
        if not self.session_on:
            self.set_state(WAITING, self.wait_message)
            return

        if self.person_ready:
            self.set_state(READY)
        elif (
            self.last_seen is not None
            and now - self.last_seen < PERSON_LOST_GRACE_SECONDS
        ):
            self.set_state(CENTERING)
        else:
            self.set_state(SEARCHING)

    def start_exercise(self) -> None:
        self.session_target = self.target_repetitions
        self.repetitions = 0
        self.started_at = time.monotonic()
        self.start_heart_rate = self.current_heart_rate()
        self.half_checked = False
        self.high_warned = False
        self.exercise_enable_pub.publish(Bool(data=True))
        self.set_state(IN_PROGRESS)

    def finish_exercise(self, reason: str, importance: str = ESSENTIAL) -> None:
        """End the exercise. The reason and the result go out as ONE message,
        so a display that shows only the latest message shows both."""
        self.exercise_enable_pub.publish(Bool(data=False))
        self.finished_at = time.monotonic()
        result = summary(self.repetitions, self.finished_at - self.started_at)
        done = ""
        if self.session_on:
            if self.session_sets > 1:
                done = f" Set {self.current_set} of {self.session_sets} done."
            if self.current_set >= self.session_sets:  # Last set: session over.
                self.session_on = False
                self.wait_message = SESSION_COMPLETE
            else:
                self.current_set += 1
            self.publish_set()
        else:
            self.wait_message = None  # Stopped with the Stop button.
        self.set_state(FINISHED, f"{reason} {result}{done}", importance)


def main(args=None) -> None:
    rclpy.init(args=args)
    node = None
    try:
        node = TrainingLogicNode()
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):  # Ctrl+C
        pass
    finally:
        if node is not None:
            node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
