#!/usr/bin/env bash
# On the robot, as /usr/local/sbin/group105_set_clock (install.sh puts it there,
# owned by root): set the clock to the laptop's, given in seconds since 1970.
# demo.sh runs it with sudo and no password; it takes nothing else, so that
# allows no more than setting the clock.
set -euo pipefail

if [[ $# -ne 1 || ! "$1" =~ ^[0-9]{10}(\.[0-9]+)?$ ]]; then
    echo 'Usage: group105_set_clock SECONDS_SINCE_1970' >&2
    exit 2
fi
exec /usr/bin/date -u -s "@$1"
