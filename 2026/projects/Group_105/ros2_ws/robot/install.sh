#!/usr/bin/env bash
# On the robot, once, with sudo, after deploy.sh has copied and built the code:
# the TurtleBot3 drivers and the guard start at boot, the laptop's demo.sh may set
# the robot's clock and start its other services, and the robot can be found.
#
#   sudo ~/group105_ws/robot/install.sh            # install, start
#   sudo ~/group105_ws/robot/install.sh --remove   # back to by hand
set -euo pipefail

here="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)"
user=ubuntu
home="/home/$user"
system_units=(turtlebot3_bringup drive_guard)
env_file=/etc/default/group105_robot
sudoers_file=/etc/sudoers.d/group105
marker=/etc/group105_robot
hook=/etc/networkd-dispatcher/configured.d/50-group105
set_clock=/usr/local/sbin/group105_set_clock

if [[ $EUID -ne 0 ]]; then
    echo 'Run it with sudo.' >&2
    exit 1
fi

if [[ "${1:-}" == --remove ]]; then
    systemctl disable --now "${system_units[@]/%/.service}" 2>/dev/null || true
    for unit in "${system_units[@]}"; do
        rm -f "/etc/systemd/system/$unit.service"
    done
    rm -f "$env_file" "$sudoers_file" "$marker" "$hook" "$set_clock"
    loginctl disable-linger "$user"
    systemctl daemon-reload
    echo 'Removed. Start the bringup and the guard by hand again; the clock needs the password again.'
    exit 0
fi

for setup in /opt/ros/jazzy/setup.bash "$home/turtlebot3_ws/install/setup.bash" \
        "$home/group105_ws/install/setup.bash"; do
    if [[ ! -f "$setup" ]]; then
        echo "Missing $setup. Run deploy.sh on the laptop first (README)." >&2
        exit 1
    fi
done

# The services must use the same ROS settings as an ssh terminal, or the laptop
# does not see them.
names=(ROS_DOMAIN_ID LDS_MODEL TURTLEBOT3_MODEL RMW_IMPLEMENTATION ROS_LOCALHOST_ONLY
       ROS_AUTOMATIC_DISCOVERY_RANGE ROS_STATIC_PEERS FASTRTPS_DEFAULT_PROFILES_FILE
       CYCLONEDDS_URI)
mismatch=0
for name in "${names[@]}"; do
    in_shell="$(sudo -u "$user" -H bash -ic "printf %s \"\${$name-}\"" 2>/dev/null </dev/null)"
    in_file="$(sed -n "s/^$name=//p" "$here/robot.env")"
    if [[ "$in_shell" != "$in_file" ]]; then
        echo "$name: '$in_shell' in ~/.bashrc, '$in_file' in robot.env" >&2
        mismatch=1
    fi
done
if [[ $mismatch -ne 0 ]]; then
    echo 'Make robot.env say the same as ~/.bashrc, then run this again.' >&2
    exit 1
fi

# A bringup or guard started by hand would fight the service over the board.
for unit_and_process in turtlebot3_bringup:lib/turtlebot3_node/turtlebot3_ros \
        drive_guard:lib/drive_guard/guard_node; do
    unit="${unit_and_process%%:*}"
    process="${unit_and_process#*:}"
    if ! systemctl is-active --quiet "$unit" && pgrep -f "$process" >/dev/null; then
        echo "$unit is running in a terminal: stop it with Ctrl+C, then run this again." >&2
        exit 1
    fi
done

# Without the password, only these: set the clock (the robot has no clock that
# runs while it is off), and start the two services again after deploy.sh. The
# clock through a script of root's that takes only a time: date itself would
# also print any file (date -f).
install -m 755 -o root -g root "$here/set_clock.sh" "$set_clock"
rule="$(mktemp)"
trap 'rm -f "$rule"' EXIT
cat > "$rule" <<RULES
$user ALL=(root) NOPASSWD: $set_clock
$user ALL=(root) NOPASSWD: /usr/bin/systemctl restart turtlebot3_bringup.service
$user ALL=(root) NOPASSWD: /usr/bin/systemctl restart drive_guard.service
RULES
visudo -cqf "$rule"
install -m 440 "$rule" "$sudoers_file"

# demo.sh tells the robot from other computers on the network by this file.
echo 'Group 105 robot (ros2_ws/robot/README.md)' > "$marker"

# The camera, the follower and the recordings are the user's own services
# (deploy.sh installs them), started by demo.sh: they keep running when the
# laptop's ssh connection drops.
loginctl enable-linger "$user"

# The package makes no folder for the configured state: make it.
if command -v networkd-dispatcher >/dev/null; then
    install -d -m 755 "$(dirname "$hook")"
    install -m 755 "$here/network_changed.sh" "$hook"
else
    echo "No networkd-dispatcher: after the robot changes networks, switch it off and on." >&2
fi

install -m 644 "$here/robot.env" "$env_file"
for unit in "${system_units[@]}"; do
    install -m 644 "$here/$unit.service" "/etc/systemd/system/$unit.service"
done
systemctl daemon-reload
systemctl enable "${system_units[@]/%/.service}"
systemctl restart "${system_units[@]/%/.service}"
echo 'Installed: the bringup and the guard start at boot. Logs: journalctl -u drive_guard -f'
