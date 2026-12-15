#!/usr/bin/env bash
# On the laptop: copy the robot's code to it and build it there. demo.sh does the
# same by itself when the robot's copy differs from the one here.
#
#   ros2_ws/robot/deploy.sh [--robot ADDRESS]
set -euo pipefail

here="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)"
# shellcheck source=robot.sh
source "$here/robot.sh"

given=""
while (( $# )); do
    case "$1" in
        --robot) given="${2:?--robot needs an address}"; shift 2 ;;
        -h|--help) sed -n '2,5p' "$0"; exit 0 ;;
        *) echo "Unknown option $1" >&2; exit 2 ;;
    esac
done

# The first time, install.sh is not on the robot yet: its address is enough.
[[ -z "$given" ]] || robot_marker=optional
address="$(find_robot "$given")"
open_robot "$address"
trap close_robot EXIT
deploy_robot "$(dirname "$here")"
echo 'The robot runs the code from here.'
