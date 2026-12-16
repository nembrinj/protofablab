"""
Find a walking person in the LiDAR scans, with the robot parked or driving.

Static mode, robot parked: the empty room always gives the same scan. The
tracker first remembers that scan. After that, a point that is clearly nearer
than the empty room, and lies on the walking path, belongs to a person.

Driving mode: the walker is first found in the same way, while the robot is
still parked. From then on the tracker follows the walker's points: in each
scan it only looks near where the walker should be. The odometry places each
scan in a fixed frame, so the robot's own movement is taken out. The empty
room is placed in the same frame, and its points are left out, so the track
cannot move from the walker onto the furniture they pass.

In both modes the empty room is only used while the robot stands where it
learned it; once the odometry shows that it has moved, the room must be
learned again. One exception: a walker lost in driving mode after the robot
has moved is looked for again on their own line, against the room placed in
the odom frame. Each group of points there is followed from scan to scan;
one that stays near where the walker was lost, or walks, is taken for the
walker. The steps are counted from the walker's points (see steps.py).
Each estimate also carries the points it was made from, to draw them (see view.py).

This module has no ROS imports, so it can be tested without ROS.
"""

from collections import Counter, deque
from dataclasses import dataclass, field, replace
import math

from lidar_person_tracker.odometry import Pose, PoseHistory
from lidar_person_tracker.steps import StepCounter
import numpy as np

BINS = 360  # one direction per degree, all around the robot
LINE_STEP_M = 0.1  # the walker's line is found to this step
MODES = ('static', 'driving')


def no_points():
    return np.empty((0, 2))


@dataclass(frozen=True)
class TrackerConfig:
    """Settings of the tracker; lengths in metres, times in seconds."""

    # Watch the floor from 0.5 m to 3.5 m in front of the robot, so that the
    # exact distance of the walking line does not have to be set for each room.
    path_distance_m: float = 2.0
    corridor_half_width_m: float = 1.5
    zone_half_length_m: float = 2.5
    facing_angle_rad: float = 0.0
    background_scans: int = 15
    background_margin_m: float = 0.2
    person_gap_m: float = 0.8
    min_points: int = 2
    speed_window_s: float = 1.0
    min_speed_span_s: float = 0.4
    max_jump_m: float = 1.0
    # A step: the walker's feet close up by step_drop_m after being apart,
    # and the walker has moved on by step_min_move_m since the feet were last
    # apart. A spread wider than step_max_spread_m is not two feet.
    step_drop_m: float = 0.12
    step_min_move_m: float = 0.15
    step_max_spread_m: float = 1.0
    # Driving mode: the walker's points are looked for within follow_radius_m
    # of where the walker should be; none for follow_lost_s and the walker
    # is lost. Points within follow_room_margin_m of the empty room are the
    # room, not the walker.
    follow_radius_m: float = 0.6
    follow_lost_s: float = 1.5
    follow_room_margin_m: float = 0.15
    # A walker lost after the robot moved is looked for within
    # refind_half_width_m of their line. A group of points seen there in
    # refind_scans scans in a row is taken for the walker if it is within
    # refind_near_m of where they were lost, or, in refind_scans scans in a
    # row, refind_move_m along the path from where it was first seen; and no
    # other group fits. Furniture that the room did not show stands still.
    refind_half_width_m: float = 0.5
    refind_scans: int = 5
    refind_near_m: float = 1.0
    refind_move_m: float = 0.2
    # The empty room is only used while the robot is within parked_m and
    # parked_rad of where it learned it. The heading in the odometry can
    # drift a little while the robot stands still, so the turn limit is wide.
    parked_m: float = 0.05
    parked_rad: float = 0.1

    def __post_init__(self):
        positive = [
            'path_distance_m', 'corridor_half_width_m', 'zone_half_length_m',
            'background_margin_m', 'person_gap_m', 'speed_window_s',
            'min_speed_span_s', 'max_jump_m', 'step_drop_m', 'step_min_move_m',
            'step_max_spread_m', 'follow_radius_m', 'follow_lost_s', 'follow_room_margin_m',
            'refind_half_width_m', 'refind_near_m', 'refind_move_m', 'parked_m', 'parked_rad',
        ]
        for name in positive:
            value = getattr(self, name)
            if not math.isfinite(value) or value <= 0:
                raise ValueError(f'{name} must be a positive number, got {value}')
        if not math.isfinite(self.facing_angle_rad):
            raise ValueError(f'facing_angle_rad must be a number, got {self.facing_angle_rad}')
        for name in ['background_scans', 'min_points', 'refind_scans']:
            value = getattr(self, name)
            if int(value) != value or value < 1:
                raise ValueError(f'{name} must be a whole number of at least 1, got {value}')
        if self.min_speed_span_s > self.speed_window_s:
            raise ValueError('min_speed_span_s must not be longer than speed_window_s')
        if self.step_drop_m >= self.step_max_spread_m:
            raise ValueError('step_drop_m must be smaller than step_max_spread_m')


@dataclass(frozen=True)
class PersonEstimate:
    """What one scan says about people on the walking path."""

    ready: bool  # False while the empty room is still being learned
    people_count: int
    position_m: float  # along the path, from the robot; NaN unless exactly one person
    speed_mps: float  # along the path, over the floor; NaN until enough scans of one person
    steps: int  # counted since the room was learned
    spread_m: float  # along the path, between the person's outermost points; NaN unless one person
    following: bool = False  # driving mode: following the walker's points
    moved: bool = False  # the robot moved since it learned the room, which is then not used
    # The points the people were found from, one (along, across) row per
    # point, from the robot, in metres.
    points_m: np.ndarray = field(default_factory=no_points, compare=False, repr=False)
    searching: bool = False  # driving mode: the walker was lost after the robot moved

    @property
    def detected(self):
        return self.people_count > 0


@dataclass(frozen=True)
class _Person:
    """One group of points on the path."""

    position_m: float  # along the path, middle between the outermost points
    spread_m: float  # along the path, between the outermost points
    across_m: float  # across the path, the median of the points
    points_m: np.ndarray = field(compare=False, repr=False)  # (along, across) rows


@dataclass(frozen=True)
class _Candidate:
    """A group of points seen on a lost walker's line in the scans in a row up to now."""

    scans: int
    position_m: float  # along the path, in the odom frame, in the last scan
    first_m: float  # position_m where it was first seen
    away_scans: int  # scans in a row, up to now, at least move_m from first_m

    @classmethod
    def first_seen(cls, position_m):
        return cls(1, position_m, position_m, 0)

    def seen_again(self, position_m, move_m):
        # In a row, so that a still thing whose points come and go is not taken to walk.
        away = abs(position_m - self.first_m) >= move_m
        return _Candidate(self.scans + 1, position_m, self.first_m,
                          self.away_scans + 1 if away else 0)


class _Walker:
    """The walker followed in driving mode, and the empty room, in the odom frame."""

    def __init__(self, stamp_s, position, across_axis, along_axis, room):
        self.across_axis = across_axis
        self.along_axis = along_axis
        self.speed_mps = 0.0
        self.room = room  # (x, y) rows
        self._across = Counter()  # how often the walker was seen at each step across the path
        self.seen(stamp_s, position)

    @classmethod
    def beside(cls, stamp_s, pose, person, facing_angle_rad, room):
        """Return the walker found from where the robot learned the room."""
        # The path's directions stay fixed in the odom frame from now on.
        facing = pose.yaw_rad + facing_angle_rad
        across_axis = np.array([math.cos(facing), math.sin(facing)])
        along_axis = np.array([-math.sin(facing), math.cos(facing)])
        position = np.array([pose.x_m, pose.y_m]) + across_axis * person.across_m \
            + along_axis * person.position_m
        return cls(stamp_s, position, across_axis, along_axis, room)

    def seen(self, stamp_s, position):
        """Take where the walker was seen, in the odom frame."""
        self.position = position
        self.seen_s = stamp_s
        self._across[round(float(np.dot(position, self.across_axis)) / LINE_STEP_M)] += 1

    @property
    def line_m(self):
        """Return where across the path the walker was seen most often, in the odom frame."""
        # Not where they were last: they may have walked away across the path.
        step, _ = self._across.most_common(1)[0]
        return step * LINE_STEP_M

    def along_from_robot(self, pose):
        """Return how far the odom frame's along-path values are from the robot's."""
        return float(np.dot([pose.x_m, pose.y_m], self.along_axis))


def in_odom(binned, pose):
    """Return the points of a binned scan taken at pose, as (x, y) rows in the odom frame."""
    seen = np.isfinite(binned)
    directions = pose.yaw_rad + np.radians(np.arange(BINS))[seen]
    return np.column_stack((pose.x_m + binned[seen] * np.cos(directions),
                            pose.y_m + binned[seen] * np.sin(directions)))


def bin_scan(ranges, angle_min, angle_increment, range_min, range_max):
    """
    Put a scan on a fixed grid of one range per degree.

    LiDAR models differ in how many beams they send, and some change the
    number from scan to scan. On a fixed grid, scans can be compared.
    A direction with no usable measurement gets infinity (nothing seen).
    """
    distances = np.asarray(ranges, dtype=float)
    if distances.ndim != 1 or distances.size == 0:
        raise ValueError('the scan has no ranges')
    if not math.isfinite(angle_min) or not math.isfinite(angle_increment) \
            or angle_increment == 0:
        raise ValueError('the scan angles are not usable')
    angles = angle_min + angle_increment * np.arange(distances.size)
    usable = np.isfinite(distances) & (distances >= range_min) & (distances <= range_max)
    index = np.round(np.degrees(angles[usable])).astype(int) % BINS
    binned = np.full(BINS, np.inf)
    np.minimum.at(binned, index, distances[usable])
    return binned


class PersonTracker:
    """Learns the empty room, then reports people on the walking path."""

    def __init__(self, config=None):
        self._config = config or TrackerConfig()
        self._angles = np.radians(np.arange(BINS)) - self._config.facing_angle_rad
        self._history = deque()  # (time, position) of the one person, newest last
        self._poses = PoseHistory()
        self._mode = 'static'
        self.relearn()

    @property
    def mode(self):
        return self._mode

    def robot_speed_mps(self, stamp_s):
        """Return the distance driven per second, from the odometry; NaN if unknown."""
        return self._poses.speed_mps(stamp_s)

    def set_mode(self, mode):
        """Choose 'static' (robot parked) or 'driving'; raise ValueError on another mode."""
        if mode not in MODES:
            raise ValueError(f'mode must be one of {", ".join(MODES)}, got {mode!r}')
        self._mode = mode
        if mode == 'static':
            self._lost = None
            if self._walker is not None:
                self._lose_walker()

    def relearn(self):
        """Forget the empty room and learn it again from the next scans."""
        config = self._config
        self._background = None
        self._room = None  # the nearest range in each direction, without the neighbours
        self._learning = []
        self._learned_pose = None
        self._walker = None
        self._lost = None  # the walker lost after the robot moved, to look for again
        self._candidates = []  # a _Candidate for each group on the lost walker's line
        self._history.clear()
        self._steps = StepCounter(config.step_drop_m, config.step_max_spread_m,
                                  config.step_min_move_m)

    def add_odometry(self, stamp_s, x_m, y_m, yaw_rad):
        """Take where the robot is in the odom frame; raise ValueError on a bad value."""
        if not all(math.isfinite(value) for value in (stamp_s, x_m, y_m, yaw_rad)):
            raise ValueError('the odometry is not a number')
        self._poses.add(stamp_s, Pose(x_m, y_m, yaw_rad))

    def update(self, stamp_s, ranges, angle_min, angle_increment, range_min, range_max):
        """Take one scan and return a PersonEstimate; raise ValueError on a bad scan."""
        if not math.isfinite(stamp_s):
            raise ValueError('the scan time is not a number')
        binned = bin_scan(ranges, angle_min, angle_increment, range_min, range_max)
        pose = self._poses.at(stamp_s)  # where the robot was at the scan; None if unknown
        if self._background is None:
            self._learn(binned)
            return PersonEstimate(False, 0, math.nan, math.nan, 0, math.nan)
        if self._walker is not None:
            return self._follow(stamp_s, binned, pose)
        if self._moved():
            if self._lost is not None:
                return self._search(stamp_s, binned, pose)
            return self._nobody(0, moved=True)

        people = self._find_people(binned)
        if len(people) != 1:
            points = np.concatenate([person.points_m for person in people]) if people \
                else no_points()
            return self._nobody(len(people), points_m=points)
        person = people[0]
        speed = self._speed(stamp_s, person.position_m)
        self._steps.update(person.spread_m, person.position_m)
        following = self._mode == 'driving' and pose is not None
        if following:
            self._start_following(stamp_s, pose, person)
        return PersonEstimate(True, 1, person.position_m, speed, self._steps.steps,
                              person.spread_m, following, points_m=person.points_m)

    def _nobody(self, people_count, following=False, moved=False, points_m=None,
                searching=False):
        """Return an estimate without a position, and forget the walker's movement."""
        self._history.clear()
        self._steps.lose_walker()
        return PersonEstimate(True, people_count, math.nan, math.nan, self._steps.steps,
                              math.nan, following, moved,
                              no_points() if points_m is None else points_m, searching)

    def _learn(self, binned):
        self._learning.append(binned)
        if len(self._learning) < self._config.background_scans:
            return
        # The nearest thing ever seen in each direction. The two neighbouring
        # directions count as well, because a beam does not hit exactly the
        # same spot in every scan.
        nearest = np.min(self._learning, axis=0)
        self._background = np.minimum(nearest, np.minimum(np.roll(nearest, 1),
                                                          np.roll(nearest, -1)))
        # For the driving mode, each range stays in its own direction, so that
        # the room's points land where its walls and furniture are.
        self._room = nearest
        self._learning = []
        self._learned_pose = self._poses.latest()

    def _moved(self):
        """Return True when the robot is no longer where it learned the empty room."""
        # The last pose the odometry gave, so a message that comes late over
        # Wi-Fi does not matter. Without any odometry, the robot is taken to
        # be parked.
        pose = self._poses.latest()
        if pose is None:
            return False
        if self._learned_pose is None:
            self._learned_pose = pose  # the odometry started after the room was learned
            return False
        distance, turn = pose.moved_from(self._learned_pose)
        return distance > self._config.parked_m or turn > self._config.parked_rad

    def _find_people(self, binned):
        """Return a _Person for each group of new points on the path, in order along it."""
        config = self._config
        new = binned < self._background - config.background_margin_m
        across = binned[new] * np.cos(self._angles[new])
        along = binned[new] * np.sin(self._angles[new])
        on_path = (np.abs(across - config.path_distance_m) <= config.corridor_half_width_m) \
            & (np.abs(along) <= config.zone_half_length_m)
        return self._group(along[on_path], across[on_path], config.person_gap_m)

    def _group(self, along, across, gap_m):
        """Split points into people where they are further apart along the path than gap_m."""
        order = np.argsort(along)
        along, across = along[order], across[order]
        if along.size == 0:
            return []
        splits = np.flatnonzero(np.diff(along) > gap_m) + 1
        # The middle between the outermost points is the middle between the
        # feet when they are apart, and the one visible leg when they cross.
        return [_Person(float(group[0] + group[-1]) / 2, float(group[-1] - group[0]),
                        float(np.median(group_across)), np.column_stack((group, group_across)))
                for group, group_across in zip(np.split(along, splits), np.split(across, splits))
                if group.size >= self._config.min_points]

    def _start_following(self, stamp_s, pose, person):
        # The robot still stands where it learned the room, so the room is
        # placed with the same pose as this scan.
        walker = _Walker.beside(stamp_s, pose, person, self._config.facing_angle_rad,
                                in_odom(self._room, pose))
        self._walker = walker
        self._lost = None
        # From now on the positions behind the speed are measured in the odom
        # frame, not from the robot.
        offset = walker.along_from_robot(pose)
        self._history = deque((time_s, position + offset) for time_s, position in self._history)
        self._steps.lose_walker()

    def _lose_walker(self):
        self._walker = None
        self._history.clear()
        self._steps.lose_walker()

    def _follow(self, stamp_s, binned, pose):
        """Find the walker's points near where the walker should be, in the odom frame."""
        config = self._config
        walker = self._walker
        person = self._find_walker(stamp_s, binned, pose) if pose is not None else None
        if person is None:
            # Not seen for too long, or the time went back: a recording started again.
            if not 0 <= stamp_s - walker.seen_s <= config.follow_lost_s:
                self._walker = None
                if self._moved() and stamp_s >= walker.seen_s:
                    # The room learned no longer fits from here: look for them
                    # again on their line, against the room in the odom frame.
                    self._lost = walker
                    self._candidates = []
                    return self._nobody(0, searching=True)
                return self._nobody(0, moved=self._moved())
            # Not seen for a moment, or no odometry for this scan: keep the
            # speed and the steps going.
            return PersonEstimate(True, 0, math.nan, math.nan, self._steps.steps, math.nan,
                                  following=True)

        walker.seen(stamp_s, walker.across_axis * person.across_m
                    + walker.along_axis * person.position_m)
        speed = self._speed(stamp_s, person.position_m)
        walker.speed_mps = speed if math.isfinite(speed) else 0.0
        self._steps.update(person.spread_m, person.position_m)
        return PersonEstimate(True, 1, person.position_m - walker.along_from_robot(pose), speed,
                              self._steps.steps, person.spread_m, following=True,
                              points_m=person.points_m)

    def _find_walker(self, stamp_s, binned, pose):
        """Return the walker as a _Person in odom-frame values, or None if no points are near."""
        walker = self._walker
        expected = walker.position + walker.along_axis * walker.speed_mps \
            * (stamp_s - walker.seen_s)
        seen = np.isfinite(binned)
        points = in_odom(binned, pose)
        near = np.hypot(*(points - expected).T) <= self._config.follow_radius_m
        near[near] = self._off_the_room(points[near], walker.room)
        # Everything else near the walker is taken to be the walker.
        people = self._group(points[near] @ walker.along_axis, points[near] @ walker.across_axis,
                             math.inf)
        if not people:
            return None
        # The same points, from the robot instead of in the odom frame.
        distances, angles = binned[seen][near], self._angles[seen][near]
        return replace(people[0], points_m=np.column_stack((distances * np.sin(angles),
                                                            distances * np.cos(angles))))

    def _search(self, stamp_s, binned, pose):
        """Look for the lost walker on their line; follow them again once sure."""
        config = self._config
        lost = self._lost
        if pose is None:  # no odometry for this scan: it cannot be placed in the odom frame
            self._candidates = []
            return self._nobody(0, searching=True)
        seen = np.isfinite(binned)
        points = in_odom(binned, pose)
        along = points @ lost.along_axis
        across = points @ lost.across_axis
        robot_along = lost.along_from_robot(pose)
        on_line = (np.abs(across - lost.line_m) <= config.refind_half_width_m) \
            & (np.abs(along - robot_along) <= config.zone_half_length_m)
        on_line[on_line] = self._off_the_room(points[on_line], lost.room)
        people = self._group(along[on_line], across[on_line], config.person_gap_m)
        # The same points, from the robot, to draw them.
        distances, angles = binned[seen][on_line], self._angles[seen][on_line]
        points_m = np.column_stack((distances * np.sin(angles), distances * np.cos(angles)))
        self._candidates = self._seen_again(people)
        walker = [person for person, candidate in zip(people, self._candidates)
                  if self._is_the_walker(candidate, lost)]
        if len(walker) != 1:  # nobody fits yet, or more than one
            if len(people) != 1:
                return self._nobody(len(people), searching=True, points_m=points_m)
            return PersonEstimate(True, 1, people[0].position_m - robot_along, math.nan,
                                  self._steps.steps, people[0].spread_m, points_m=points_m,
                                  searching=True)
        person = walker[0]
        lost.seen(stamp_s, lost.across_axis * person.across_m
                  + lost.along_axis * person.position_m)
        lost.speed_mps = 0.0
        self._walker = lost
        self._lost = None
        self._candidates = []
        self._history.clear()
        self._steps.lose_walker()
        own = np.abs(along[on_line] - person.position_m) <= person.spread_m / 2 + 1e-9
        return PersonEstimate(True, 1, person.position_m - robot_along, math.nan,
                              self._steps.steps, person.spread_m, following=True,
                              points_m=points_m[own])

    def _seen_again(self, people):
        """Return a _Candidate for each person: one from the last scan, if near enough."""
        last = self._candidates
        candidates = [_Candidate.first_seen(person.position_m) for person in people]
        # The nearest pairs first, so that someone new does not take over the
        # candidate of someone standing next to them.
        pairs = sorted((abs(candidate.position_m - person.position_m), new, old)
                       for new, person in enumerate(people)
                       for old, candidate in enumerate(last))
        matched_new, matched_old = set(), set()
        for gap_m, new, old in pairs:
            if gap_m > self._config.follow_radius_m:
                break
            if new not in matched_new and old not in matched_old:
                candidates[new] = last[old].seen_again(people[new].position_m,
                                                       self._config.refind_move_m)
                matched_new.add(new)
                matched_old.add(old)
        return candidates

    def _is_the_walker(self, candidate, lost):
        """Return True for a candidate seen long enough, near where they were lost or walking."""
        config = self._config
        near = abs(candidate.position_m - float(np.dot(lost.position, lost.along_axis))) \
            <= config.refind_near_m
        walked = candidate.away_scans >= config.refind_scans
        return candidate.scans >= config.refind_scans and (near or walked)

    def _off_the_room(self, points, room):
        """Return which points are further than follow_room_margin_m from all of the room."""
        if points.size == 0 or room.size == 0:
            return np.ones(len(points), dtype=bool)
        gaps = np.hypot(points[:, None, 0] - room[None, :, 0],
                        points[:, None, 1] - room[None, :, 1])
        return gaps.min(axis=1) > self._config.follow_room_margin_m

    def _speed(self, stamp_s, position):
        """Fit a line to the recent positions; its slope is the speed."""
        config = self._config
        history = self._history
        if history:
            last_stamp, last_position = history[-1]
            if stamp_s <= last_stamp or abs(position - last_position) > config.max_jump_m:
                history.clear()  # time went back, or this is someone else
        history.append((stamp_s, position))
        while stamp_s - history[0][0] > config.speed_window_s:
            history.popleft()
        if len(history) < 3 or stamp_s - history[0][0] < config.min_speed_span_s:
            return math.nan
        times, positions = np.array(history).T
        return float(np.polyfit(times - times[0], positions, 1)[0])
