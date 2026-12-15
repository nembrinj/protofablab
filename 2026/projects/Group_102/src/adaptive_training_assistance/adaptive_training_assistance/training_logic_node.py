#!/usr/bin/env python3
"""Session flow, heart-rate checks and spoken feedback.

WAITING -Start-> SEARCHING -> CENTERING -> READY -thumbs up-> IN_PROGRESS
  -thumbs down / target / heart-rate break-> FINISHED -> READY (next set),
  or WAITING after the last set or Stop.

Heart rate: a set starts only below start_below. At halfway a small rise ends
the set with a break and a fast rise warns; above max_heart_rate it warns once.
Below EMERGENCY_HEART_RATE for EMERGENCY_SECONDS: simulated ambulance call.

Inputs:  /training/enable, /training/settings, /person/position, /person/ready,
         /gesture, /exercise/rep_event, /heart_rate
Outputs: /training/status, /training/feedback, /training/set, /training/voice,
         /exercise/enable, /training/emergency
"""

import json
import random
import time

from rclpy.node import Node
from std_msgs.msg import Bool, Float32, String

from adaptive_training_assistance.common import LATCHED_QOS, PersonConfirmation, run
from adaptive_training_assistant_msgs.msg import PersonPosition

# Defaults; the trainer changes them on the dashboard.
TARGET_REPETITIONS = 10  # Repetitions per set.
SETS = 3  # Sets per session.
SLOW_RISE_AT_HALF = 5.0  # Smaller rise at halfway = break.
FAST_RISE_AT_HALF = 30.0  # Bigger rise at halfway = warning.
MAX_EXPECTED_HEART_RATE = 150.0  # Above = "very high" warning.
START_BELOW_HEART_RATE = 100.0  # A set starts only below this.
FEEDBACK_LEVEL = 1  # 1 = detailed, 2 = moderate, 3 = minimal.

HEART_RATE_TIMEOUT_SECONDS = 5.0  # Older readings are ignored.
EMERGENCY_HEART_RATE = 40.0  # Below this (0 = no contact, ignored)...
EMERGENCY_SECONDS = 10.0  # ...this long = emergency.
EMERGENCY_NUMBER = "144"  # Swiss ambulance (shown, never dialled).

FINISHED_HOLD_SECONDS = 5.0  # Show the result this long.
BREAK_SECONDS = 60.0  # Rest after a heart-rate break.
POSITIONING_REPEAT_SECONDS = 10.0  # Say "looking"/"lining up" at most this often.

# Message importance.
SAFETY = "SAFETY"  # Health: always spoken.
ESSENTIAL = "ESSENTIAL"  # Start, end, instructions.
MILESTONE = "MILESTONE"  # Progress, e.g. halfway.
DETAIL = "DETAIL"  # Every repetition.
SPOKEN_AT_LEVEL = {  # Feedback level -> what is spoken.
    1: {SAFETY, ESSENTIAL, MILESTONE, DETAIL},
    2: {SAFETY, ESSENTIAL, MILESTONE},
    3: {SAFETY, ESSENTIAL},
}

# Session states.
WAITING = "WAITING"  # Until Start on the dashboard.
SEARCHING = "SEARCHING"
CENTERING = "CENTERING"
READY = "READY"
IN_PROGRESS = "IN_PROGRESS"
FINISHED = "FINISHED"

BE_CAREFUL = (
    "Take it easy, and give me a thumbs down if you want to stop."  # After a warning.
)

EXERCISES = {  # id -> (name, spoken description); counted by exercise_counter.
    "arm_raises": (
        "Arm raises",
        "Raise both arms above your shoulders, then lower them.",
    ),
}
DEFAULT_EXERCISE = "arm_raises"

VOICES = {
    "en_US-amy-low",
    "en_US-lessac-low",
    "en_US-ryan-low",
    "en_GB-alan-low",
}  # Piper voices on the Pi.
DEFAULT_VOICE = "en_US-amy-low"
DEFAULT_VOICE_SPEED = 0.85  # Smaller = faster.

SESSION_COMPLETE = "That was the whole session!"  # Before the summary.

FEEDBACK = {  # Several phrasings, so it sounds less repetitive.
    WAITING: ["Hey! Press Start whenever you're ready."],
    SEARCHING: [
        "Let me find you.",
        "Hold on, I'm looking for you.",
        "Where did you go? Let me look around.",
    ],
    CENTERING: [
        "I see you! Let me line up with you.",
        "Found you. Give me a moment to get into position.",
        "There you are. I'm just aligning myself.",
    ],
}
POSITIONING_STATES = {SEARCHING, CENTERING}
VOICE_NODE = "voice_feedback_node"  # Speaks on the Pi.


def spoken_duration(seconds: float) -> str:
    minutes, secs = divmod(max(0, round(seconds)), 60)
    parts = []
    if minutes:
        parts.append(f"{minutes} minute{'s' if minutes != 1 else ''}")
    if secs or not minutes:
        parts.append(f"{secs} second{'s' if secs != 1 else ''}")
    return " ".join(parts)


def summary(repetitions: int, seconds: float) -> str:
    plural = "s" if repetitions != 1 else ""
    return f"You did {repetitions} repetition{plural} in {spoken_duration(seconds)}."


def number(settings: dict, key: str, low: float, high: float, current):
    """settings[key] if it is a number in [low, high], otherwise `current`."""
    value = settings.get(key)
    if (
        isinstance(value, (int, float))
        and not isinstance(value, bool)
        and low <= value <= high
    ):
        return type(current)(value)
    return current


class TrainingLogicNode(Node):
    def __init__(self) -> None:
        super().__init__("training_logic")

        self.state = None
        self.last_said = {}  # Positioning state -> when last spoken.
        self.wait_message = None  # Said on entering WAITING (None = default).
        self.unheard = None  # (text, state) the voice node missed: resent later.
        self.voice_seen_at = None  # When the voice node was first seen.
        self.last_settings = None  # Last settings logged.
        self.session_on = False  # Start/Stop from the dashboard.
        self.started_ns = time.time_ns()  # Older Start (latched) is ignored.
        self.session_sets = SETS  # Sets of the running session.
        self.current_set = 0  # Set in progress or next (1 = first).
        self.person_ready = False
        self.person = PersonConfirmation()  # CENTERING only for a confirmed person.
        self.reset_session_stats()
        self.repetitions = 0
        self.started_at = None
        self.finished_at = None
        self.hold_seconds = FINISHED_HOLD_SECONDS  # How long FINISHED lasts.
        self.after_break = False  # The next READY comes after a break.
        self.heart_rate = None  # Latest reading (bpm).
        self.heart_rate_time = None
        self.start_heart_rate = None  # At the start of the set.
        self.half_checked = False
        self.high_warned = False  # "Very high" already said.
        self.low_since = None  # Below EMERGENCY_HEART_RATE since.
        self.low_last = None  # Last such reading.
        self.emergency = False  # Ambulance (simulated) called.
        # Trainer settings (dashboard).
        self.target_repetitions = TARGET_REPETITIONS
        self.sets = SETS
        self.max_heart_rate = MAX_EXPECTED_HEART_RATE
        self.start_below = START_BELOW_HEART_RATE
        self.feedback_level = FEEDBACK_LEVEL
        self.slow_rise = SLOW_RISE_AT_HALF
        self.fast_rise = FAST_RISE_AT_HALF
        self.session_target = TARGET_REPETITIONS  # Target of the running set.
        self.exercise = DEFAULT_EXERCISE
        self.voice = DEFAULT_VOICE
        self.voice_speed = DEFAULT_VOICE_SPEED
        self.voice_published = False
        self.break_seconds = BREAK_SECONDS

        # Latched topics: nodes and dashboards that start later still get them.
        self.feedback_pub = self.create_publisher(String, "/training/feedback", 10)
        self.voice_pub = self.create_publisher(String, "/training/voice", LATCHED_QOS)
        self.status_pub = self.create_publisher(String, "/training/status", LATCHED_QOS)
        self.exercise_enable_pub = self.create_publisher(Bool, "/exercise/enable", 10)
        self.set_pub = self.create_publisher(String, "/training/set", LATCHED_QOS)  # "2/3"
        self.emergency_pub = self.create_publisher(String, "/training/emergency", LATCHED_QOS)

        self.create_subscription(PersonPosition, "/person/position", self.position_callback, 10)
        self.create_subscription(Bool, "/person/ready", self.ready_callback, LATCHED_QOS)
        self.create_subscription(String, "/gesture", self.gesture_callback, 10)
        self.create_subscription(String, "/exercise/rep_event", self.rep_event_callback, 10)
        self.create_subscription(Float32, "/heart_rate", self.heart_rate_callback, 10)
        self.create_subscription(String, "/training/settings", self.settings_callback, LATCHED_QOS)
        self.create_subscription(Bool, "/training/enable", self.enable_callback, LATCHED_QOS)
        self.create_timer(0.1, self.update_positioning_state)

        self.exercise_enable_pub.publish(Bool(data=False))
        self.publish_set()
        self.emergency_pub.publish(String(data=""))
        self.get_logger().info("Training logic started")
        self.set_state(WAITING)

    # --- Publishing -------------------------------------------------------

    def say(self, text: str, importance: str = ESSENTIAL) -> None:
        """Speak `text` if the feedback level includes its importance."""
        if importance not in SPOKEN_AT_LEVEL[self.feedback_level]:
            return
        self.feedback_pub.publish(String(data=text))
        self.unheard = None if self.voice_connected() else (text, self.state)

    def voice_connected(self) -> bool:
        return any(
            info.node_name == VOICE_NODE
            for info in self.get_subscriptions_info_by_topic("/training/feedback")
        )

    def say_unheard(self) -> None:
        """Send again a message the voice node missed (see self.unheard)."""
        if self.unheard is None:
            return
        if not self.voice_connected():
            self.voice_seen_at = None
            return
        # Wait 1 s for the connection, or it is lost again.
        now = time.monotonic()
        if self.voice_seen_at is None:
            self.voice_seen_at = now
        if now - self.voice_seen_at < 1.0:
            return
        text, state = self.unheard
        self.unheard = None
        if state == self.state:
            self.feedback_pub.publish(String(data=text))

    def set_state(
        self, state: str, feedback: str | None = None, importance: str = ESSENTIAL
    ) -> None:
        if state == self.state:
            return
        self.state = state
        self.status_pub.publish(String(data=state))
        self.get_logger().info(f"State: {state}")
        if feedback is None and state in POSITIONING_STATES:
            now = time.monotonic()
            if (
                now - self.last_said.get(state, -POSITIONING_REPEAT_SECONDS)
                < POSITIONING_REPEAT_SECONDS
            ):
                return  # Said a moment ago: do not repeat it.
            self.last_said[state] = now
        self.say(feedback or self.state_feedback(state), importance)

    def state_feedback(self, state: str) -> str:
        """What to say when entering `state`; READY and IN_PROGRESS name the set."""
        sets = self.session_sets
        if state == READY:
            if self.current_set <= 1:
                text = f"All set! We're doing {EXERCISES[self.exercise][0].lower()}"
                text += f", set 1 of {sets}." if sets > 1 else "."
                return text + " Give me a thumbs up when you're ready."
            text = f"Ready for set {self.current_set} of {sets}? Thumbs up when you're ready."
            if self.after_break:
                self.after_break = False
                text = "Break's over! " + text
            return text
        if state == IN_PROGRESS:
            if self.current_set <= 1:
                return f"Let's go! {EXERCISES[self.exercise][1]} Thumbs down anytime to stop."
            return "Here we go! Thumbs down anytime to stop."
        return random.choice(FEEDBACK[state])

    def publish_set(self) -> None:
        self.set_pub.publish(String(data=f"{self.current_set}/{self.session_sets}"))

    # --- Inputs -----------------------------------------------------------

    def position_callback(self, msg: PersonPosition) -> None:
        if msg.person_detected:
            self.person.seen(time.monotonic())

    def enable_callback(self, msg: Bool, info) -> None:
        """Start: new session from set 1. Stop: end the whole session."""
        if msg.data and info["source_timestamp"] < self.started_ns:
            self.get_logger().info(
                "Ignoring a Start pressed before this node started; press Start again"
            )
            return
        if self.emergency:  # Start/Stop clears the alert.
            self.emergency = False
            self.emergency_pub.publish(String(data=""))
        if msg.data:
            if self.session_on:
                return  # Already running.
            self.low_since = None
            self.person = PersonConfirmation()  # Always search anew.
            self.person_ready = False
            self.last_said = {}
            self.reset_session_stats()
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
            if self.state == IN_PROGRESS:  # Set result + session summary.
                self.finish_exercise("Okay, we'll stop here.", session_end=True)
            else:  # E.g. searching or during a break.
                self.after_break = False
                self.hold_seconds = FINISHED_HOLD_SECONDS
                text = f"Okay, we'll stop here. {self.session_summary()}"
                self.get_logger().info(f"Session finished: {text}")
                self.show_result(text)
            self.current_set = 0
        self.publish_set()

    def ready_callback(self, msg: Bool) -> None:
        self.person_ready = bool(msg.data)

    def gesture_callback(self, msg: String) -> None:
        if msg.data == "start" and self.state == READY:
            # Only when rested, or the halfway rise looks too small.
            heart_rate = self.current_heart_rate()
            if heart_rate is not None and heart_rate > self.start_below:
                self.say(
                    f"Your heart rate is {round(heart_rate)}. Let's rest a little longer, "
                    "then give me a thumbs up.",
                    SAFETY,
                )
                return
            self.start_exercise()
        elif msg.data == "stop" and self.state == IN_PROGRESS:
            self.finish_exercise("Okay, we'll stop here.")

    def heart_rate_callback(self, msg: Float32) -> None:
        self.heart_rate = float(msg.data)
        self.heart_rate_time = time.monotonic()
        if self.state == IN_PROGRESS:
            self.session_peak_heart_rate = max(
                self.session_peak_heart_rate, self.heart_rate
            )
        self.get_logger().info(
            f"Heart rate: {self.heart_rate:.0f} bpm", throttle_duration_sec=30.0
        )
        # Warn once; the user decides.
        if (
            self.state == IN_PROGRESS
            and not self.high_warned
            and self.heart_rate > self.max_heart_rate
        ):
            self.high_warned = True
            self.say(f"Your heart rate is very high. {BE_CAREFUL}", SAFETY)
        self.check_emergency()

    def check_emergency(self) -> None:
        """Below EMERGENCY_HEART_RATE for EMERGENCY_SECONDS in a session: emergency."""
        now, heart_rate = self.heart_rate_time, self.heart_rate
        if (
            not self.session_on
            or self.emergency
            or not 0.0 < heart_rate < EMERGENCY_HEART_RATE
        ):
            self.low_since = None
            return
        # A gap in the readings restarts the count.
        if self.low_since is None or now - self.low_last > HEART_RATE_TIMEOUT_SECONDS:
            self.low_since = now
        self.low_last = now
        if now - self.low_since >= EMERGENCY_SECONDS:
            self.call_emergency()

    def call_emergency(self) -> None:
        """Stop the session; simulated ambulance call (spoken and on the dashboard)."""
        self.emergency = True
        bpm = round(self.heart_rate)
        alert = (
            f"Heart rate {bpm} bpm for {EMERGENCY_SECONDS:.0f} seconds. "
            f"Calling an ambulance ({EMERGENCY_NUMBER})."
        )
        self.get_logger().error(f"EMERGENCY: {alert} (simulated, no real call)")
        self.emergency_pub.publish(String(data=alert))
        text = (
            f"Your heart rate is very low, {bpm}. I'm calling an ambulance now. "
            "Please sit down and stay calm, help is on the way."
        )
        self.session_on = False
        self.after_break = False
        self.wait_message = "Please stay where you are."
        self.current_set = 0
        self.publish_set()
        self.hold_seconds = FINISHED_HOLD_SECONDS
        self.show_result(text, SAFETY)

    def settings_callback(self, msg: String) -> None:
        """Trainer settings from the dashboard (JSON); invalid values are ignored."""
        try:
            settings = json.loads(msg.data)
        except ValueError:
            self.get_logger().warning(f"Ignoring invalid settings: {msg.data}")
            return
        if not isinstance(settings, dict):
            return
        reps = number(settings, "target_repetitions", 1, 100, self.target_repetitions)
        self.target_repetitions = reps
        self.sets = number(settings, "sets", 1, 10, self.sets)  # From the next session.
        if not self.session_on:
            self.session_sets = self.sets
            self.publish_set()
        self.max_heart_rate = number(settings, "max_heart_rate", 80, 220, self.max_heart_rate)
        self.start_below = number(settings, "start_below_heart_rate", 60, 200, self.start_below)
        self.slow_rise = number(settings, "slow_rise_at_half", 0, 80, self.slow_rise)
        self.fast_rise = number(settings, "fast_rise_at_half", 0, 80, self.fast_rise)
        self.break_seconds = number(settings, "break_seconds", 10, 600, self.break_seconds)
        self.feedback_level = number(settings, "feedback_level", 1, 3, self.feedback_level)
        if settings.get("exercise") in EXERCISES:
            self.exercise = settings["exercise"]
        voice = settings.get("voice") if settings.get("voice") in VOICES else self.voice
        speed = number(settings, "voice_speed", 0.6, 1.5, self.voice_speed)
        # Voice sent first time, then only on change (each change = a test sentence).
        if not self.voice_published or (voice, speed) != (self.voice, self.voice_speed):
            self.voice, self.voice_speed = voice, speed
            self.voice_published = True
            self.voice_pub.publish(String(data=json.dumps({"voice": voice, "length_scale": speed})))
        if msg.data != self.last_settings:  # The dashboard resends often: log changes.
            self.last_settings = msg.data
            self.get_logger().info(f"Trainer settings: {msg.data}")

    def current_heart_rate(self) -> float | None:
        """Latest heart rate, or None if too old."""
        if (
            self.heart_rate_time is None
            or time.monotonic() - self.heart_rate_time > HEART_RATE_TIMEOUT_SECONDS
        ):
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
            self.finish_exercise("You did it, target reached!")
            return
        if not self.half_checked and self.repetitions >= self.session_target // 2:
            self.half_checked = True
            self.check_heart_rate_at_half()
            return
        self.say_progress()

    def say_progress(self) -> None:
        """Encouragement after a repetition (DETAIL)."""
        heart_rate = self.current_heart_rate()
        if self.repetitions == 1:
            text = "Nice start!"
        elif self.repetitions % 3 == 0 and heart_rate is not None:
            text = f"Heart rate {round(heart_rate)}, you're doing fine."
        else:
            text = f"{self.repetitions} of {self.session_target}."
        self.say(text, DETAIL)

    # --- Heart rate ---------------------------------------------------------

    def check_heart_rate_at_half(self) -> None:
        """Halfway: rise too small = break, too fast = warning."""
        remaining = self.session_target - self.repetitions
        keep_going = f"Halfway there! {remaining} to go."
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
            self.finish_exercise(
                "Your heart rate isn't going up as expected.", SAFETY, rest=True
            )
        elif rise > self.fast_rise:
            self.say(f"Your heart rate is rising quickly. {BE_CAREFUL}", SAFETY)
        elif self.high_warned:  # Already warned: no "doing great" now.
            self.say(keep_going, MILESTONE)
        else:
            self.say(f"Great work! {keep_going}", MILESTONE)

    # --- Flow -------------------------------------------------------------

    def update_positioning_state(self) -> None:
        """Outside a set, follow the robot (SEARCHING/CENTERING/READY)."""
        self.say_unheard()
        now = time.monotonic()
        if self.state == IN_PROGRESS:
            return
        if self.state == FINISHED and now - self.finished_at < self.hold_seconds:
            return
        if not self.session_on:
            self.set_state(WAITING, self.wait_message)
            return

        if self.person_ready:
            self.set_state(READY)
        elif self.person.is_confirmed(now):
            self.set_state(CENTERING)
        else:
            self.set_state(SEARCHING)

    def reset_session_stats(self) -> None:
        self.sets_done = 0
        self.session_repetitions = 0
        self.session_seconds = 0.0
        self.session_peak_heart_rate = 0.0

    def session_summary(self) -> str:
        """The whole session in one or two short sentences."""
        if self.sets_done == 0:
            return "We didn't finish any sets this time."
        sets, reps = self.sets_done, self.session_repetitions
        text = (
            f"In total: {sets} set{'s' if sets != 1 else ''}, {reps} "
            f"repetition{'s' if reps != 1 else ''}, "
            f"{spoken_duration(self.session_seconds)} of exercise."
        )
        if self.session_peak_heart_rate > 0:
            text += f" Your heart rate peaked at {round(self.session_peak_heart_rate)}."
        return text + " Well done!"

    def show_result(self, text: str, importance: str = ESSENTIAL) -> None:
        """Go to FINISHED with `text` (said even if already FINISHED, e.g. in a break)."""
        self.exercise_enable_pub.publish(Bool(data=False))
        self.finished_at = time.monotonic()
        if self.state == FINISHED:
            self.say(text, importance)
        else:
            self.set_state(FINISHED, text, importance)

    def start_exercise(self) -> None:
        self.session_target = self.target_repetitions
        self.repetitions = 0
        self.started_at = time.monotonic()
        self.start_heart_rate = self.current_heart_rate()
        self.half_checked = False
        self.high_warned = False
        self.exercise_enable_pub.publish(Bool(data=True))
        self.set_state(IN_PROGRESS)

    def finish_exercise(
        self,
        reason: str,
        importance: str = ESSENTIAL,
        rest: bool = False,
        session_end: bool = False,
    ) -> None:
        """End the set: reason + result in ONE message (the dashboard needs both).
        session_end (Stop): add the session summary."""
        seconds = time.monotonic() - self.started_at
        result = summary(self.repetitions, seconds)
        self.sets_done += 1
        self.session_repetitions += self.repetitions
        self.session_seconds += seconds
        if session_end:
            self.hold_seconds = FINISHED_HOLD_SECONDS
            self.after_break = False
            text = f"{reason} {result} {self.session_summary()}"
            self.get_logger().info(f"Session finished: {text}")
            self.show_result(text, importance)
            return
        done = ""
        next_set = self.session_on and self.current_set < self.session_sets
        self.hold_seconds = (
            self.break_seconds if rest and next_set else FINISHED_HOLD_SECONDS
        )
        self.after_break = rest and next_set
        if self.session_on:
            if self.session_sets > 1:
                done = f" Set {self.current_set} of {self.session_sets} done."
            if self.current_set >= self.session_sets:  # Last set: session over.
                self.session_on = False
                self.wait_message = f"{SESSION_COMPLETE} {self.session_summary()}"
            else:
                self.current_set += 1
            self.publish_set()
        else:
            self.wait_message = None  # Stopped with the Stop button.
        if self.after_break:
            done += f" Let's take a break of {spoken_duration(self.break_seconds)}, then the next set."
        elif rest:
            done += " Let's rest now."
        self.get_logger().info(f"Set finished: {reason} {result}{done}")
        self.show_result(f"{reason} {result}{done}", importance)


def main() -> None:
    run(TrainingLogicNode)


if __name__ == "__main__":
    main()
