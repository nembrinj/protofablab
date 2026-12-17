# shellcheck shell=bash
# Sourced by demo.sh and deploy.sh on the laptop: find the robot on the network
# this laptop is on, run commands on it over one ssh connection, check that only
# the guard sends to its wheels, and fetch its recordings. test_robot.sh checks
# the last two.

ROBOT_USER="${ROBOT_USER:-ubuntu}"
ROBOT_ON_PROFAB=192.168.1.105  # the address ProFab has given the robot so far
# On the robot, in ~/group105_ws: what deploy.sh copies there and builds.
ROBOT_PACKAGES=(gait_interfaces drive_guard lidar_person_tracker walker_follower)
# Files that are made here by building or testing, not part of the code.
ROBOT_NOT_CODE=(__pycache__ .pytest_cache)

# The robot's host key is kept under one name, whatever address it has: a search
# of the network then only gets into this robot, never into another group's.
# demo.sh --sim keeps the key of the computer itself under another name.
robot_key_alias="${robot_key_alias:-group105-robot}"
robot_cache="${XDG_CACHE_HOME:-$HOME/.cache}/group105/$robot_key_alias"  # its last address
robot_socket="${XDG_RUNTIME_DIR:-/tmp}/group105_robot_$$"
robot_ssh=(-o BatchMode=yes -o ConnectTimeout=3 -o "HostKeyAlias=$robot_key_alias")
robot_host_check=yes
# deploy.sh --robot: the robot has no marker before install.sh, which comes with
# the first deploy.
robot_marker=required

# Print the address of the robot and remember it, or say why there is none.
# $1: the address to use (--robot), or empty to look for the robot.
find_robot() {
    local given="$1" address error
    if [[ -n "$given" ]]; then
        if ! ssh-keygen -F "$robot_key_alias" >/dev/null 2>&1; then
            robot_host_check=accept-new  # the first time: keep the key of this computer
        fi
        if error="$(is_robot "$given" 2>&1)"; then
            remember_robot "$given"
            return 0
        fi
        [[ -z "$error" ]] || echo "$error" >&2
        if [[ "$error" == *'Host key verification failed'* ]]; then
            echo "Another computer's key is kept for the robot: ssh-keygen -R $robot_key_alias, then again." >&2
        else
            echo "No Group 105 robot at $given: switched on? ssh-copy-id done? install.sh run?" >&2
        fi
        return 1
    fi
    if ! ssh-keygen -F "$robot_key_alias" >/dev/null 2>&1; then
        echo 'The robot is not known here yet: once, give its address with --robot ADDRESS.' >&2
        return 1
    fi
    for address in "$(cat "$robot_cache" 2>/dev/null)" "$ROBOT_ON_PROFAB"; do
        if [[ -n "$address" ]] && is_robot "$address" 2>/dev/null; then
            remember_robot "$address"
            return 0
        fi
    done
    echo 'Looking for the robot on this network...' >&2
    for address in $(hosts_with_ssh); do
        if is_robot "$address" 2>/dev/null; then
            remember_robot "$address"
            return 0
        fi
    done
    echo 'Robot not found. Is it on, and on the same network as this laptop?' >&2
    echo 'It joins ProFab or the hotspot, whichever it hears best (README, "Network").' >&2
    return 1
}

# Whether $1 is the robot: our ssh key gets in, its host key is the one kept,
# and it has the file install.sh leaves there.
is_robot() {
    local check='test -f /etc/group105_robot'
    [[ $robot_marker == required ]] || check=true
    ssh "${robot_ssh[@]}" -o StrictHostKeyChecking="$robot_host_check" "$ROBOT_USER@$1" \
        "$check" </dev/null
}

remember_robot() {
    mkdir -p "$(dirname "$robot_cache")"
    echo "$1" > "$robot_cache"
    echo "$1"
}

# The addresses on this laptop's network that take ssh connections.
hosts_with_ssh() {
    local device cidr own prefix base count i ip
    device="$(ip -4 route show default | awk '{ print $5; exit }')"
    cidr="$(ip -4 -o addr show ${device:+dev "$device"} scope global | awk '{ print $4; exit }')"
    [[ -n "$cidr" ]] || return 0
    own="${cidr%/*}"
    prefix="${cidr#*/}"
    if (( prefix < 22 )); then
        echo "This network (/$prefix) is too big to search: give --robot ADDRESS." >&2
        return 0
    fi
    base=$(( $(ip_to_int "$own") & (0xffffffff << (32 - prefix)) & 0xffffffff ))
    count=$(( 1 << (32 - prefix) ))
    for (( i = 1; i < count - 1; i++ )); do
        ip="$(int_to_ip $(( base + i )))"
        [[ "$ip" == "$own" ]] && continue
        ( timeout 1 bash -c "exec 3<>/dev/tcp/$ip/22" 2>/dev/null && echo "$ip" ) &
        (( i % 256 == 0 )) && wait
    done
    wait
}

ip_to_int() {
    local a b c d
    IFS=. read -r a b c d <<< "$1"
    echo $(( (a << 24) | (b << 16) | (c << 8) | d ))
}

int_to_ip() {
    echo "$(( $1 >> 24 & 255 )).$(( $1 >> 16 & 255 )).$(( $1 >> 8 & 255 )).$(( $1 & 255 ))"
}

# One ssh connection for every later command; close_robot ends it.
open_robot() {
    ROBOT_ADDRESS="$1"
    ssh "${robot_ssh[@]}" -o StrictHostKeyChecking=yes -o ServerAliveInterval=5 \
        -fNM -S "$robot_socket" -o ControlPersist=yes "$ROBOT_USER@$ROBOT_ADDRESS"
}

close_robot() {
    ssh -S "$robot_socket" -O exit "$ROBOT_USER@$ROBOT_ADDRESS" 2>/dev/null || true
}

robot() {
    ssh -S "$robot_socket" "${robot_ssh[@]}" "$ROBOT_USER@$ROBOT_ADDRESS" "$@"
}

# The same, in a session of its own: a second Ctrl+C in the terminal does not
# reach it, so it can stop what runs on the robot.
robot_detached() {
    setsid -w ssh -S "$robot_socket" "${robot_ssh[@]}" "$ROBOT_USER@$ROBOT_ADDRESS" "$@" </dev/null
}

# The paths of the robot's code, from the workspace: the packages, and this folder.
robot_code() {
    echo "${ROBOT_PACKAGES[@]/#/src/}" robot
}

# A fingerprint of the robot's code in the workspace ($1).
code_fingerprint() {
    local skip=() name
    for name in "${ROBOT_NOT_CODE[@]}"; do
        skip+=(-not -path "*/$name/*")
    done
    # shellcheck disable=SC2046  # robot_code gives several paths
    (cd "$1" && find $(robot_code) -type f "${skip[@]}" | LC_ALL=C sort | xargs sha256sum | sha256sum)
}

# The fingerprint of the code the robot runs: deploy_robot leaves it there once
# the code is built and its services are in place, so a failed build shows.
deployed_fingerprint() {
    robot 'cat ~/group105_ws/.deployed 2>/dev/null' || true
}

# Copy the robot's code from the workspace ($1) to it and build it there.
deploy_robot() {
    local ws="$1" skip=() name missing
    echo "Copying the code to the robot ($ROBOT_ADDRESS)..." >&2
    for name in "${ROBOT_NOT_CODE[@]}"; do
        skip+=(--exclude="$name")
    done
    # shellcheck disable=SC2046  # robot_code gives several paths
    (cd "$ws" && tar -cf - "${skip[@]}" $(robot_code)) \
        | robot "mkdir -p ~/group105_ws && cd ~/group105_ws && rm -f .deployed && rm -rf $(robot_code) && tar -xf -"

    echo 'Building it there (about a minute)...' >&2
    if ! robot "source /opt/ros/jazzy/setup.bash && cd ~/group105_ws \
            && colcon build --packages-select ${ROBOT_PACKAGES[*]} > build.log 2>&1"; then
        robot 'tail -n 30 ~/group105_ws/build.log' >&2
        echo 'The build failed on the robot (above; all of it in ~/group105_ws/build.log there).' >&2
        return 1
    fi

    # Packages from apt that the robot's code needs.
    # shellcheck disable=SC2016  # expanded on the robot
    missing="$(robot 'source /opt/ros/jazzy/setup.bash; for package in rviz_2d_overlay_msgs usb_cam compressed_image_transport; do ros2 pkg prefix $package >/dev/null 2>&1 || echo -n "$package "; done')"
    if [[ -n "$missing" ]]; then
        echo "Missing on the robot: $missing. With internet there (on the hotspot):" >&2
        echo '  sudo apt install ros-jazzy-rviz-2d-overlay-msgs ros-jazzy-usb-cam ros-jazzy-image-transport-plugins' >&2
    fi

    # The services demo.sh starts, as the user's own.
    robot 'mkdir -p ~/.config/systemd/user && cd ~/group105_ws/robot \
        && cp walker_follower@.service robot_camera.service robot_record@.service ~/.config/systemd/user/ \
        && systemctl --user daemon-reload'

    if ! robot 'test -f /etc/group105_robot'; then
        echo 'Now, once, on the robot: sudo ~/group105_ws/robot/install.sh' >&2
    elif ! robot 'cd ~/group105_ws/robot && cmp -s drive_guard.service /etc/systemd/system/drive_guard.service \
            && cmp -s turtlebot3_bringup.service /etc/systemd/system/turtlebot3_bringup.service \
            && cmp -s robot.env /etc/default/group105_robot'; then
        echo 'The services changed: on the robot, sudo ~/group105_ws/robot/install.sh' >&2
    else
        robot 'sudo -n systemctl restart drive_guard.service'  # the guard runs the new code
    fi
    code_fingerprint "$ws" | robot 'cat > ~/group105_ws/.deployed'
}

# The senders in the output of ros2 topic info -v, as "GID namespace/name" lines.
cmd_vel_publishers() {
    awk '
        /^Node name:/ { name = $3 }
        /^Node namespace:/ { space = ($3 == "/" ? "" : $3) }
        /^Endpoint type:/ { publisher = ($3 == "PUBLISHER") }
        /^GID:/ && publisher { print $2, space "/" name }'
}

# Whether only the guard sends to the wheels (/cmd_vel): anything else there, a
# teleop or a test left running here or on the robot, drives the robot past it.
# Says why not, and returns 1. ROS is asked here and on the robot, where it
# finds the robot's own programs without the Wi-Fi; each sender counts once, by
# its ID (a second guard shows as a second). ROS finds the programs one by one,
# and a lost message delays one by 3 s (the guard also restarts after a deploy).
# So the senders count once the robot's own answer shows the guard and they
# have stayed the same for at least 5 s; at most 30 s.
check_cmd_vel() {
    local deadline=$(( SECONDS + 30 )) state="" same_since=$SECONDS settled=false
    local senders="" guard_there=false here there
    while (( SECONDS < deadline )); do
        here="$({ timeout --foreground 10 ros2 topic info -v /cmd_vel 2>/dev/null || true; } \
            | cmd_vel_publishers)"
        # shellcheck disable=SC2016  # expanded on the robot
        there="$(robot 'set -a && . /etc/default/group105_robot && set +a \
            && source /opt/ros/jazzy/setup.bash && timeout 10 ros2 topic info -v /cmd_vel' \
            </dev/null 2>/dev/null | cmd_vel_publishers)" || there=""
        senders="$(printf '%s\n%s\n' "$here" "$there" | sed '/^$/d' | LC_ALL=C sort -u \
            | cut -d ' ' -f 2 | LC_ALL=C sort | paste -sd ' ' -)"
        guard_there=false
        if grep -q ' /drive_guard$' <<< "$there"; then
            guard_there=true
        fi
        if [[ "$senders $guard_there" != "$state" ]]; then
            state="$senders $guard_there" same_since=$SECONDS
        elif [[ $guard_there == true ]] && (( SECONDS - same_since >= 6 )); then
            settled=true
            break
        fi
        sleep 1
    done
    if [[ -n "$senders" && "$senders" != /drive_guard ]]; then
        echo "Something other than the guard sends to /cmd_vel: $senders." >&2
        echo 'Anything else there drives the robot past the guard: stop it (teleop: cmd_vel:=/drive_guard/cmd_vel), then again.' >&2
        return 1
    elif [[ $guard_there == false ]]; then
        echo 'ROS on the robot does not show the guard sending to /cmd_vel. Is the guard running there (journalctl -u drive_guard)?' >&2
        echo 'If it is: on the robot, ros2 daemon stop, then again.' >&2
        return 1
    elif [[ $settled == false ]]; then
        echo 'The guard was found late; something else on /cmd_vel may not be found yet: run demo.sh again.' >&2
        return 1
    fi
}

# The files of a recording with their checksums, run in its folder.
RECORDING_SUMS="find . -type f -print0 | LC_ALL=C sort -z | xargs -0 -r sha256sum"

# Copy the robot's recordings that are not in RECORDINGS yet, and delete each on
# the robot once every file of it is here with the same checksum. Files added
# here (the video, a .DS_Store from the Mac's Finder) do not count; a file
# missing or different here, or a robot that does not answer, keeps it there.
# After Ctrl+C (copy_stopped=true), the rest waits for the end of the next demo.
fetch_recordings() {
    local name size there
    mkdir -p "$RECORDINGS"
    for name in $(robot 'ls ~/recordings 2>/dev/null'); do
        [[ ${copy_stopped:-false} == false ]] || break
        if [[ ! -e "$RECORDINGS/$name" ]]; then
            size="$(robot "du -sh ~/recordings/$name | cut -f1")"
            echo "Copying the recording $name ($size) to $RECORDINGS (Ctrl+C: later, at the next demo)..."
            rm -rf "${RECORDINGS:?}/.partial-$name"
            mkdir "$RECORDINGS/.partial-$name"
            if ! { robot "tar -C ~/recordings -cf - $name" | tar -C "$RECORDINGS/.partial-$name" -xf - \
                    && mv "$RECORDINGS/.partial-$name/$name" "$RECORDINGS/$name" \
                    && rmdir "$RECORDINGS/.partial-$name"; }; then
                continue
            fi
        fi
        there="$(robot "cd ~/recordings/$name && $RECORDING_SUMS")" || continue
        if [[ -n "$there" ]] && (cd "$RECORDINGS/$name" \
                && sha256sum --check --quiet --strict <<< "$there" >/dev/null 2>&1); then
            robot "rm -rf ~/recordings/$name" && echo "Deleted $name on the robot: the copy here is whole."
        else
            echo "Kept $name on the robot: the copy in $RECORDINGS differs from it." >&2
        fi
    done
}
