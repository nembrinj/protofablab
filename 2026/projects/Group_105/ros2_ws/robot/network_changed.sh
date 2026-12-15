#!/bin/sh
# Installed by install.sh in /etc/networkd-dispatcher/configured.d/. ROS announces
# the addresses the robot had when it started: once the Wi-Fi has joined another
# network, with other addresses, start the robot's ROS services again.
[ "$IFACE" = wlan0 ] || exit 0
now="$(ip -4 -o addr show dev wlan0 scope global | awk '{ print $4 }' | sort | tr '\n' ' ')"
before="$(cat /run/group105_wlan0 2>/dev/null || true)"
echo "$now" > /run/group105_wlan0
if [ -n "$before" ] && [ "$before" != "$now" ]; then
    logger -t group105 "wlan0 is now $now(was $before): starting the ROS services again"
    systemctl try-restart turtlebot3_bringup.service drive_guard.service
fi
