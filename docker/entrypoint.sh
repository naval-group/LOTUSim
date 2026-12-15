#!/bin/bash
# Sources ROS 2 and the LOTUSim workspace, then runs the container's command.
set -e
# shellcheck disable=SC1090
source "/opt/ros/${ROS_DISTRO}/setup.bash"
# shellcheck disable=SC1091
source "${LOTUSIM_WS}/install/setup.bash"
export GZ_SIM_SYSTEM_PLUGIN_PATH="${LOTUSIM_WS}/install/lib"
export GZ_SIM_RESOURCE_PATH="${LOTUSIM_PATH}/assets:${LOTUSIM_PATH}/assets/models"
exec "$@"
