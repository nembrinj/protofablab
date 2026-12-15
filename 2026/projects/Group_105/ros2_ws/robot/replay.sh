# shellcheck shell=bash
# A demo played again from the robot's recording (demo.sh --replay): what the
# robot sent comes from the recording, and this laptop's side of the demo runs
# again as it did. Sourced by demo.sh; checked by test_robot.sh.

# What the robot sent. What the laptop worked out (/gait/*, /session/*) is worked
# out again, and nothing that drives (/cmd_vel, /drive_guard/cmd_vel) is played.
# ros2 bag play skips the topics a recording does not have.
# shellcheck disable=SC2034  # played by demo.sh
REPLAY_TOPICS=(/scan /odom /tf /tf_static /person/state
    /camera/image_raw/compressed /camera/camera_info
    /lidar_person_tracker/markers /lidar_person_tracker/panel
    /walker_follower/markers /walker_follower/panel)
# How long the session may take to start (the camera's model, RViz).
REPLAY_START_S="${REPLAY_START_S:-90}"

# The folder of the recording $1: a folder, or the name of one in RECORDINGS.
recording_folder() {
    local folder="$1"
    [[ -d "$folder" ]] || folder="$RECORDINGS/$1"
    if [[ ! -s "$folder/metadata.yaml" ]]; then
        echo "No recording $1: give its folder, or its name in $RECORDINGS." >&2
        return 1
    fi
    (cd "$folder" && pwd)
}

# Whether the recording in the folder $1 has the topic $2.
recorded() {
    grep -qx " *name: $2" "$1/metadata.yaml"
}

# Wait until something here listens to each of the topics $2...: the session's
# nodes, and RViz, are up. Gives up when the process $1 (the session) ends, or
# after REPLAY_START_S seconds.
wait_for_listeners() {
    local session="$1" topic count until_s=$(( SECONDS + REPLAY_START_S ))
    shift
    for topic in "$@"; do
        while :; do
            # It fails while nothing publishes or listens to the topic yet.
            count="$(ros2 topic info "$topic" 2>/dev/null | sed -n 's/^Subscription count: //p')" \
                || count=0
            (( ${count:-0} > 0 )) && break
            if ! kill -0 "$session" 2>/dev/null; then
                echo 'The session ended before the replay could start (its messages above).' >&2
                return 1
            fi
            if (( SECONDS >= until_s )); then
                echo "Nothing here listens to $topic after $REPLAY_START_S s (the session's messages above)." >&2
                return 1
            fi
            sleep 1
        done
    done
}

# The length of the recording in the folder $1, as "2 min 8 s".
recording_length() {
    local ns
    ns="$(sed -n '/^  duration:/{n;s/^ *nanoseconds: //p;}' "$1/metadata.yaml")"
    ns="${ns:-0}"
    echo "$(( ns / 60000000000 )) min $(( ns / 1000000000 % 60 )) s"
}
