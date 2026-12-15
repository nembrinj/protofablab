#!/bin/sh
# Before a ROS service starts on the robot. ROS announces the addresses the robot
# has when it starts, and the laptop can only reach those of the network it is on.
# The robot's fixed address on ProFab comes as soon as the Wi-Fi joins a network,
# the one the network gives it (DHCP) a moment later: wait for that one, and after
# 30 s go on with what there is (a network without DHCP).
i=0
while [ "$i" -lt 30 ]; do
    ip -4 -o addr show scope global dynamic | grep -q inet && exit 0
    sleep 1
    i=$((i + 1))
done
until ip -4 -o addr show scope global | grep -q inet; do
    sleep 1
done
