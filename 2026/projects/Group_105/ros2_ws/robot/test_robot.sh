#!/usr/bin/env bash
# Checks of check_cmd_vel and fetch_recordings in robot.sh, and of replay.sh,
# without ROS and without the robot. check_cmd_vel: what ROS answers here and on
# the robot is made up, and the clock (SECONDS) moves on only when the check
# waits. fetch_recordings: the robot's home is a folder here. replay.sh: a
# recording made up in that folder, and the session's start made up as well.
# Run from anywhere: bash ros2_ws/robot/test_robot.sh
set -uo pipefail

here_dir="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)"
# shellcheck source=robot.sh
source "$here_dir/robot.sh"

GUARD='01.0f.aa:/drive_guard'  # the guard on the robot, as GID:namespace/name
failures=0

# What ROS answers to ros2 topic info -v /cmd_vel, for senders given as GID:name.
answer() {
    local sender name
    echo 'Type: geometry_msgs/msg/TwistStamped'
    for sender in "$@"; do
        name="${sender#*:}"
        printf '\nNode name: %s\nNode namespace: %s\nEndpoint type: PUBLISHER\nGID: %s\n' \
            "${name##*/}" "$(dirname "$name")" "${sender%%:*}"
    done
    printf '\nNode name: turtlebot3_node\nNode namespace: /\nEndpoint type: SUBSCRIPTION\nGID: 01.0f.bb\n'
}

# The made-up ROS: HERE and THERE are the senders seen on the laptop and on the
# robot; THERE_FROM_S is when the robot first answers; THERE_FAILS makes it fail.
# shellcheck disable=SC2086,SC2317  # HERE and THERE are lists of senders; replaced for replay.sh
ros2() { answer $HERE; }
robot() {
    if [[ $THERE_FAILS == true ]] || (( SECONDS - start_s < THERE_FROM_S )); then
        return 1
    fi
    # shellcheck disable=SC2086  # a list of senders
    answer $THERE
}
timeout() {
    while [[ "$1" == -* ]]; do shift; done
    shift
    "$@"
}
sleep() { SECONDS=$(( SECONDS + $1 )); }

# check NAME EXPECTED_STATUS EXPECTED_TEXT: runs check_cmd_vel with HERE, THERE...
check() {
    local name="$1" status_wanted="$2" text_wanted="$3" said status
    start_s=$SECONDS
    said="$(check_cmd_vel 2>&1)"
    status=$?
    if [[ $status -ne $status_wanted || "$said" != *"$text_wanted"* ]]; then
        echo "FAIL $name: status $status (wanted $status_wanted), said: ${said:-nothing}"
        failures=$(( failures + 1 ))
    else
        echo "ok   $name"
    fi
}

THERE_FAILS=false THERE_FROM_S=0

HERE="$GUARD" THERE="$GUARD"
check 'only the guard, seen here and on the robot, counts once' 0 ''

HERE="$GUARD" THERE="$GUARD 01.0f.cc:/teleop_keyboard"
check 'a teleop on the robot is refused' 1 'Something other than the guard sends to /cmd_vel: /drive_guard /teleop_keyboard.'

HERE="$GUARD 02.0e.dd:/_ros2cli_42" THERE="$GUARD"
check 'a sender on the laptop is refused' 1 '/_ros2cli_42 /drive_guard.'

HERE="$GUARD" THERE="$GUARD 01.0f.ee:/drive_guard"
check 'a second guard is refused' 1 'sends to /cmd_vel: /drive_guard /drive_guard.'

HERE="$GUARD 02.0e.dd:/x/teleop" THERE="$GUARD"
check 'a namespace shows' 1 ': /drive_guard /x/teleop.'

HERE="$GUARD" THERE="$GUARD" THERE_FAILS=true
check 'the robot not answering is refused, though the laptop sees only the guard' 1 \
    'ROS on the robot does not show the guard'
THERE_FAILS=false

HERE="" THERE=""
check 'no guard at all is refused' 1 'ROS on the robot does not show the guard'

HERE="$GUARD" THERE="$GUARD" THERE_FROM_S=26
check 'a guard found too late to settle is refused' 1 'The guard was found late'

HERE="$GUARD" THERE="$GUARD" THERE_FROM_S=10
check 'a robot that answers after 10 s still passes' 0 ''
THERE_FROM_S=0

# fetch_recordings, with the robot's home a folder here. SUMS_FAIL makes the
# robot fail to give the checksums.
robot_home="$(mktemp -d)"
RECORDINGS="$(mktemp -d)/recordings"
trap 'rm -rf "$robot_home" "$(dirname "$RECORDINGS")"' EXIT
SUMS_FAIL=false
robot() {
    [[ $SUMS_FAIL == true && "$*" == *sha256sum* ]] && return 1
    HOME="$robot_home" bash -c "$*"
}

# on_robot NAME: a recording of two files on the robot.
on_robot() {
    mkdir -p "$robot_home/recordings/$1"
    echo "scans of $1" > "$robot_home/recordings/$1/$1_0.mcap"
    echo "about $1" > "$robot_home/recordings/$1/metadata.yaml"
}

# expect NAME TEST...: one check of what fetch_recordings left, a test as for [[ ]].
expect() {
    local name="$1"
    shift
    if "$@"; then
        echo "ok   $name"
    else
        echo "FAIL $name"
        failures=$(( failures + 1 ))
    fi
}
same() { diff -r "$1" "$2" >/dev/null; }

on_robot demo_1
fetch_recordings >/dev/null 2>&1
expect 'a new recording is copied whole' \
    test "$(cat "$RECORDINGS/demo_1/demo_1_0.mcap")" == 'scans of demo_1'
expect '...and then deleted on the robot' test ! -e "$robot_home/recordings/demo_1"

on_robot demo_2
cp -r "$robot_home/recordings/demo_2" "$RECORDINGS/"
echo 'Finder' > "$RECORDINGS/demo_2/.DS_Store"
echo 'video' > "$RECORDINGS/demo_2/demo_2_camera.mp4"
said="$(fetch_recordings 2>&1)"
expect 'one already here whole, its video and a .DS_Store besides, is deleted on the robot' \
    test ! -e "$robot_home/recordings/demo_2"
expect '...without copying it again' test "$said" == 'Deleted demo_2 on the robot: the copy here is whole.'

on_robot demo_3
mkdir -p "$RECORDINGS/demo_3"
cp "$robot_home/recordings/demo_3/metadata.yaml" "$RECORDINGS/demo_3/"
echo 'scans of demo_3, cut sho' > "$RECORDINGS/demo_3/demo_3_0.mcap"
said="$(fetch_recordings 2>&1)"
expect 'one that differs here is kept on the robot' \
    test -e "$robot_home/recordings/demo_3/demo_3_0.mcap"
expect '...with a warning' test "$said" == "Kept demo_3 on the robot: the copy in $RECORDINGS differs from it."
rm -rf "$robot_home/recordings/demo_3" "$RECORDINGS/demo_3"

on_robot demo_4
mkdir -p "$RECORDINGS/demo_4"
fetch_recordings >/dev/null 2>&1
expect 'one with a file missing here is kept on the robot' \
    test -e "$robot_home/recordings/demo_4/demo_4_0.mcap"
rm -rf "$RECORDINGS/demo_4"
SUMS_FAIL=true
fetch_recordings >/dev/null 2>&1
SUMS_FAIL=false
expect 'one whose checksums the robot does not give is copied, but kept on the robot' \
    same "$robot_home/recordings/demo_4" "$RECORDINGS/demo_4"
rm -rf "$robot_home/recordings/demo_4" "$RECORDINGS/demo_4"

on_robot demo_5
copy_stopped=true fetch_recordings >/dev/null 2>&1
expect 'after Ctrl+C nothing more is copied' test ! -e "$RECORDINGS/demo_5"
expect '...or deleted on the robot' test -e "$robot_home/recordings/demo_5/demo_5_0.mcap"

# replay.sh, with a recording in RECORDINGS: its metadata only.
# shellcheck source=replay.sh
source "$here_dir/replay.sh"
mkdir -p "$RECORDINGS/demo_6"
cat > "$RECORDINGS/demo_6/metadata.yaml" <<'YAML'
rosbag2_bagfile_information:
  version: 9
  storage_identifier: mcap
  duration:
    nanoseconds: 127960586249
  starting_time:
    nanoseconds_since_epoch: 1797352920722955536
  message_count: 2
  topics_with_message_count:
    - topic_metadata:
        name: /camera/image_raw/compressed
        type: sensor_msgs/msg/CompressedImage
      message_count: 1
    - topic_metadata:
        name: /scan
        type: sensor_msgs/msg/LaserScan
      message_count: 1
YAML
not() { ! "$@"; }

expect 'a recording is found by its name in RECORDINGS' \
    test "$(recording_folder demo_6)" == "$RECORDINGS/demo_6"
expect '...or by its folder' test "$(recording_folder "$RECORDINGS/demo_6/")" == "$RECORDINGS/demo_6"
said="$(recording_folder demo_7 2>&1)"
expect 'one that is not there is refused' \
    test "$said" == "No recording demo_7: give its folder, or its name in $RECORDINGS."
mkdir "$RECORDINGS/demo_8"
expect '...and so is a folder without a recording' not recording_folder demo_8 2>/dev/null
expect 'the camera in a recording is seen' recorded "$RECORDINGS/demo_6" /camera/image_raw/compressed
expect '...and a topic it lacks' not recorded "$RECORDINGS/demo_6" /camera/camera_info
expect '...even one whose name begins the same' not recorded "$RECORDINGS/demo_6" /camera
expect 'its length' test "$(recording_length "$RECORDINGS/demo_6")" == '2 min 7 s'

# What ROS here answers to ros2 topic info: something listens from LISTENING_FROM_S,
# and before, the topic is not known; the session's process ends at SESSION_ENDS_S.
ros2() {
    if (( SECONDS - start_s < LISTENING_FROM_S )); then
        echo "Unknown topic '$3'" >&2
        return 1
    fi
    echo 'Type: sensor_msgs/msg/LaserScan'
    echo 'Publisher count: 0'
    echo 'Subscription count: 2'
}
# shellcheck disable=SC2317  # called by wait_for_listeners
kill() { [[ "$1" == -0 ]] && (( SECONDS - start_s < SESSION_ENDS_S )); }

# listen NAME EXPECTED_STATUS EXPECTED_TEXT: runs wait_for_listeners on two
# topics, with set -e as in demo.sh.
listen() {
    local name="$1" status_wanted="$2" text_wanted="$3" said status
    start_s=$SECONDS
    said="$(set -e; wait_for_listeners 4242 /person/state /scan 2>&1; echo 'went on')"
    status=$?
    if [[ $status -ne $status_wanted || "$said" != *"$text_wanted"* ]]; then
        echo "FAIL $name: status $status (wanted $status_wanted), said: ${said:-nothing}"
        failures=$(( failures + 1 ))
    else
        echo "ok   $name"
    fi
}

LISTENING_FROM_S=0 SESSION_ENDS_S=1000
listen 'a session that listens already is played to at once' 0 'went on'
LISTENING_FROM_S=60
listen 'a session that takes a minute to start is waited for' 0 'went on'
LISTENING_FROM_S=1000
listen 'one that never listens is given up' 1 'Nothing here listens to /person/state after 90 s'
SESSION_ENDS_S=5
listen 'one that ends is given up at once' 1 'The session ended before the replay could start'
unset -f kill ros2

if (( failures )); then
    echo "$failures failed."
    exit 1
fi
echo 'All passed.'
