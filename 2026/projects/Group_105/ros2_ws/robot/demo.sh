#!/usr/bin/env bash
# On the laptop: the whole demo with one command. It finds the robot, sets its
# clock, brings its code up to date, starts the tracker, the follower, the camera
# and a recording on it, and the session here. Ctrl+C stops all of it, copies
# the recordings here, deletes each on the robot once it is here whole, and makes
# the camera's video of each in its folder.
#
#   ros2_ws/robot/demo.sh left|right [options] [-- more session launch arguments]
#   ros2_ws/robot/demo.sh --replay RECORDING [left|right] [--no-camera] [--no-rviz] [--view demo]
#
#   left, right       the side of the robot the walking path is on
#   --no-camera       without the camera
#   --no-record       without a recording on the robot
#   --no-rviz         without RViz
#   --view demo       RViz for an audience: the camera beside the map, no grid
#                     and no start box (--view full, the default: all of it)
#   --robot ADDRESS   the robot's address, when it cannot be found
#   --sim             with the simulation (walk_simulation) on this computer in
#                     place of the robot, which it refuses
#   --replay RECORDING
#                     a demo again, from its recording (its folder, or its name in
#                     RECORDINGS), on this computer alone and without the robot; the
#                     side only if the recording does not say it
#
# This laptop's own settings, if any, in ~/.config/group105/demo.env (README).
# FOLLOW_ARGS adds launch arguments for the tracker and the follower on the robot.
set -euo pipefail

here="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)"
ws="$(dirname "$here")"
settings="${XDG_CONFIG_HOME:-$HOME/.config}/group105/demo.env"

side="" camera=true record=true rviz=true given="" sim=false view=full replay=""
while (( $# )); do
    case "$1" in
        left|right) side="$1"; shift ;;
        --no-camera) camera=false; shift ;;
        --no-record) record=false; shift ;;
        --no-rviz) rviz=false; shift ;;
        --view) view="${2:?--view needs full or demo}"; shift 2 ;;
        --robot) given="${2:?--robot needs an address}"; shift 2 ;;
        --sim) sim=true; shift ;;
        --replay) replay="${2:?--replay needs a recording}"; shift 2 ;;
        --) shift; break ;;
        -h|--help) sed -n '/^set -euo pipefail/q;2,$p' "$0"; exit 0 ;;
        *) echo "Unknown option $1 (--help)" >&2; exit 2 ;;
    esac
done
if [[ $view != full && $view != demo ]]; then
    echo "--view full or --view demo, not $view" >&2
    exit 2
fi
if [[ -n "$replay" ]]; then
    if [[ -n "$given" || $sim == true || $record == false ]]; then
        echo '--replay runs on this computer alone: without --robot, --sim or --no-record.' >&2
        exit 2
    fi
elif [[ -z "$side" ]]; then
    echo 'Say which side of the robot the walking path is on: demo.sh left or demo.sh right' >&2
    exit 2
fi

# This laptop's settings: where the dashboard runs (BROKER_HOST), the Python
# environment with the pose model's packages (VENV), the camera's models (MODEL_DIR), where the
# recordings go (RECORDINGS).
BROKER_HOST=localhost
VENV="$(dirname "$ws")/.venv-ros"
MODEL_DIR="$(dirname "$ws")/walk_analysis_with_camera/models"
RECORDINGS="$HOME/recordings"
if [[ -f "$settings" ]]; then
    # shellcheck source=/dev/null
    source "$settings"
fi

line() { printf '%-8s %s\n' "$1" "$2"; }

camera_state="$([[ $camera == true ]] && echo on || echo off)"
if [[ -n "$replay" ]]; then
    # shellcheck source=replay.sh
    source "$here/replay.sh"
    folder="$(recording_folder "$replay")"
    if [[ $camera == true ]] && ! recorded "$folder" /camera/image_raw/compressed; then
        camera=false camera_state='not in the recording'
    fi
fi

set +u
# shellcheck source=/dev/null
source /opt/ros/jazzy/setup.bash
if [[ $camera == true ]]; then
    if [[ ! -f "$VENV/bin/activate" || ! -d "$MODEL_DIR" ]]; then
        echo "The camera needs VENV ($VENV) and MODEL_DIR ($MODEL_DIR): set them in $settings, or --no-camera." >&2
        exit 1
    fi
    # shellcheck source=/dev/null
    source "$VENV/bin/activate"
fi
# shellcheck source=/dev/null
source "$ws/install/setup.bash"
set -u

session_args=(on_robot:=true "rviz:=$rviz" "view:=$view" "broker_host:=$BROKER_HOST")
if [[ $camera == true ]]; then
    session_args+=(with_camera:=true start_camera:=false "model_dir:=$MODEL_DIR")
fi

# A replay (replay.sh): the robot's side from the recording, this laptop's side
# run again, as in the demo. None of the robot's steps further down.
if [[ -n "$replay" ]]; then
    # Nothing may reach the robot: ROS stays on this computer, on a domain of
    # its own (the robot is on 105, the simulation on 77, the tests on 78).
    export ROS_DOMAIN_ID=79 ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST
    unset ROS_STATIC_PEERS FASTRTPS_DEFAULT_PROFILES_FILE
    ros2 daemon stop >/dev/null 2>&1 || true
    # The camera's results count only if their frames are recent: on the
    # recording's clock, as in the demo. Its frames show in either view.
    session_args+=(use_sim_time:=true rviz_camera:=true)
    listeners=(/person/state)
    [[ $camera == true ]] && listeners+=(/camera/image_raw/compressed)
    [[ $rviz == true ]] && listeners+=(/scan)
    if recorded "$folder" /lidar_person_tracker/markers; then
        drawings='from the recording'
    else
        # Recorded before the robot kept them: the tracker and the follower draw
        # them here, from the scans, as on the robot (session.launch.py redraw).
        if [[ -z "$side" ]]; then
            side="$(python3 "$here/path_side.py" "$folder")"
        fi
        session_args+=(redraw:=true "facing_angle_rad:=$([[ $side == left ]] && echo 1.5708 || echo -1.5708)")
        listeners+=(/redraw/person/state)
        drawings="drawn here from the scans, the path on the robot's $side"
    fi

    line Replay "$(basename "$folder"), $(recording_length "$folder")"
    line Camera "$camera_state"
    line Drawing "$drawings"
    line RViz "$([[ $rviz == true ]] && echo "$view" || echo off)"
    ros2 launch walk_session session.launch.py "${session_args[@]}" "$@" &
    session=$!
    # Ctrl+C reaches the session's nodes from the terminal. Otherwise they are
    # sent it here; ros2 launch, which ignores it in the background, ends with them.
    by_hand=false
    # shellcheck disable=SC2317  # run by the trap
    end_replay() {
        local status=$? i
        set +e
        trap '' INT TERM HUP
        [[ $by_hand == true ]] || pkill -INT -P "$session"
        # RViz misses it while it starts: what is left after 15 s is ended.
        for (( i = 0; i < 30; i++ )); do
            kill -0 "$session" 2>/dev/null || break
            sleep 0.5
        done
        pkill -TERM -P "$session"
        wait "$session"
        exit "$status"
    }
    trap end_replay EXIT
    trap 'by_hand=true; exit 130' INT
    trap 'exit 129' HUP
    trap 'exit 143' TERM

    wait_for_listeners "$session" "${listeners[@]}"
    echo 'Ctrl+C ends the replay.'
    ros2 bag play "$folder" --clock --topics "${REPLAY_TOPICS[@]}"
    sleep 3  # the last walk to the dashboard: the camera's last steps, then the reporter
    exit 0
fi

if [[ $sim == true ]]; then
    # The simulation runs on this computer: its ssh key under another name than
    # the robot's, so that --sim never gets to the robot.
    robot_key_alias=group105-sim
    given="${given:-127.0.0.1}"
fi
# shellcheck source=robot.sh
source "$here/robot.sh"

address="$(find_robot "$given")"
open_robot "$address"

domain="$(robot "sed -n 's/^ROS_DOMAIN_ID=//p' /etc/default/group105_robot" 2>/dev/null || true)"
# walk_simulation runs only on ROS_DOMAIN_ID 77, the robot on 105.
if [[ $sim == true ]] && { [[ "$domain" != 77 ]] \
        || robot 'systemctl is-active --quiet turtlebot3_bringup'; }; then
    echo "--sim: $address runs the robot's drivers or is not on ROS_DOMAIN_ID 77; not starting the follower there." >&2
    close_robot
    exit 1
fi

started=()  # the robot's services this script started, to stop at the end
recording=""
copy_stopped=false
finish() {
    local status=$? unit
    # Nothing may keep the robot's services running: no error, no second Ctrl+C,
    # no closed terminal or pipe.
    set +e
    trap '' INT PIPE HUP
    # One by one, the follower first: it stops the robot.
    for unit in "${started[@]}"; do
        robot_detached "systemctl --user stop $unit" \
            || echo "Could not stop $unit: on the robot, systemctl --user stop $unit" >&2
    done
    (( ${#started[@]} )) && echo 'Stopped the follower, the camera and the recording on the robot.'
    if [[ -n "$recording" ]]; then
        trap 'copy_stopped=true; echo; echo "Stopped copying: the rest at the end of the next demo."' INT
        fetch_recordings
        make_videos
    fi
    trap - INT
    close_robot
    exit "$status"
}
trap finish EXIT

# The camera's video of each recording here that has none yet, in its folder.
make_videos() {
    local folder name
    if ! command -v ffmpeg >/dev/null; then
        echo 'No ffmpeg here, so no videos of the camera: sudo apt install ffmpeg' >&2
        return
    fi
    for folder in "$RECORDINGS"/demo_*/; do
        [[ $copy_stopped == false ]] || break
        name="$(basename "$folder")"
        [[ -e "$folder/${name}_camera.mp4" || ! -s "$folder/metadata.yaml" ]] && continue
        python3 "$here/camera_video.py" "$folder" || true
    done
}

# The robot has no clock that runs while it is off, and ProFab gives it no time.
if robot "sudo -n /usr/local/sbin/group105_set_clock $(date -u +%s.%N)" >/dev/null 2>&1; then
    before="$(date +%s.%N)"
    on_robot="$(robot 'date +%s.%N')"
    after="$(date +%s.%N)"
    offset="$(awk -v a="$before" -v b="$after" -v r="$on_robot" 'BEGIN { printf "%.2f", r - (a + b) / 2 }')"
    line Clock "$offset s off"
else
    line Clock 'not set: sudo wants the password there (install.sh not run?)'
fi

# A demo that lost the robot before its end leaves its services running there:
# a second follower must not start next to the old one.
# shellcheck disable=SC2016  # expanded on the robot
leftover="$(robot 'systemctl --user list-units --state=active --plain --no-legend \
    "walker_follower@*" robot_camera.service "robot_record@*" | cut -d " " -f 1' | paste -sd ' ' -)"
if [[ -n "$leftover" ]]; then
    line Robot "stopping what an earlier demo left running: $leftover"
    robot "systemctl --user stop $leftover"
fi
if robot "pgrep -f 'lib/walker_follower/[f]ollower_node'" >/dev/null; then
    echo 'A follower started by hand runs on the robot: stop it there first (Ctrl+C in its terminal).' >&2
    exit 1
fi

if [[ "$(deployed_fingerprint)" != "$(code_fingerprint "$ws")" ]]; then
    line Code 'the robot runs other code than here: deploying it'
    deploy_robot "$ws"
else
    line Code 'the same as here'
fi

if [[ $sim == false ]]; then
    states="$(robot 'systemctl is-active turtlebot3_bringup drive_guard' | paste -sd ' ' - || true)"
    if [[ "$states" != 'active active' ]]; then
        echo "The robot's bringup and guard are not running ($states): journalctl -u turtlebot3_bringup -u drive_guard there." >&2
        exit 1
    fi
fi

# ROS on this laptop talks to the robot directly: ProFab drops the messages by
# which ROS finds the other computers on its own.
export ROS_DOMAIN_ID="${domain:-${ROS_DOMAIN_ID:-0}}"
export ROS_STATIC_PEERS="$ROBOT_ADDRESS"
export FASTRTPS_DEFAULT_PROFILES_FILE="$ws/fastdds_peers.xml"
ros2 daemon stop >/dev/null 2>&1 || true

check_cmd_vel || exit 1
line /cmd_vel 'only from the guard'

follow_args="${FOLLOW_ARGS:-}"
if [[ $sim == true ]]; then
    follow_args+=" use_sim_time:=true"
    session_args+=(use_sim_time:=true)
fi

robot "systemctl --user set-environment FOLLOW_ARGS='$follow_args'"
if [[ $camera == true ]]; then
    started+=(robot_camera.service)
    if ! robot 'systemctl --user start robot_camera.service'; then
        echo 'The camera did not start: on the robot, journalctl --user -u robot_camera -n 30; or --no-camera.' >&2
        exit 1
    fi
fi
if [[ $record == true ]]; then
    free_kb="$(robot 'df --output=avail -k ~ | tail -n 1')"
    if (( free_kb < 2000000 )); then
        line Record "no: only $(( free_kb / 1000 )) MB free on the robot (delete old ones in ~/recordings there)"
    else
        recording="demo_$(date +%Y%m%d_%H%M%S)"
        started+=("robot_record@$recording.service")
        if ! robot "systemctl --user start robot_record@$recording.service"; then
            line Record "failed: systemctl --user status robot_record@$recording on the robot"
            recording=""
        fi
    fi
fi
started=("walker_follower@$side.service" "${started[@]}")
if ! robot "systemctl --user start walker_follower@$side.service"; then
    echo "The follower did not start: on the robot, journalctl --user -u walker_follower@$side -n 30" >&2
    exit 1
fi

# With the type given, echo waits for the topic; without it, it gives up at once
# while the follower is still starting.
if ! timeout --foreground 30 ros2 topic echo --once /person/state \
        gait_interfaces/msg/PersonState >/dev/null 2>&1; then
    echo "No walker state from the robot after 30 s." >&2
    robot "systemctl --user --no-pager status walker_follower@$side.service | tail -n 15" >&2 || true
    echo "If it runs there: ROS here cannot reach the robot at $ROBOT_ADDRESS (README, \"Network\")." >&2
    exit 1
fi

line Robot "$ROBOT_ADDRESS, the path on its $side"
if [[ $sim == false ]]; then
    volts="$(timeout --foreground 10 ros2 topic echo --once --field voltage /battery_state sensor_msgs/msg/BatteryState 2>/dev/null | head -n 1 || true)"
    if [[ -z "$volts" ]]; then
        line Battery 'no reading'
    elif awk -v v="$volts" 'BEGIN { exit !(v < 11.5) }'; then
        line Battery "$(printf '%.1f' "$volts") V: charge it soon"
    else
        line Battery "$(printf '%.1f' "$volts") V"
    fi
fi
line Camera "$camera_state"
line Record "${recording:-no}"
echo 'Ctrl+C ends the demo.'

ros2 launch walk_session session.launch.py "${session_args[@]}" "$@" || true
