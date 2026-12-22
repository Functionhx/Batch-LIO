#!/bin/bash
# Container entrypoint: source the image ROS 2 distribution (and the workspace install if present).
set -e
source "/opt/ros/${ROS_DISTRO:-jazzy}/setup.bash"
if [ -f /ws/install/setup.bash ]; then
  source /ws/install/setup.bash
fi
exec "$@"
