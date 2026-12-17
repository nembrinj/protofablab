#!/bin/sh
# Before a ROS service starts on the robot. ROS announces the addresses the robot
# has when it starts, and the laptop can only reach those of the network it is on.
# The network gives the robot its address (DHCP) a moment after the Wi-Fi has
# joined it: wait for that one, and after 30 s go on with any address there is (a
# network without DHCP).
i=0
while [ "$i" -lt 30 ]; do
    ip -4 -o addr show scope global dynamic | grep -q inet && exit 0
    sleep 1
    i=$((i + 1))
done
until ip -4 -o addr show scope global | grep -q inet; do
    sleep 1
done
