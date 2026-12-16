#!/bin/bash
set -e
# shellcheck disable=SC1091
source /opt/ros/noetic/setup.bash
# shellcheck disable=SC1091
source /visplanner/devel/setup.bash
exec "$@"
