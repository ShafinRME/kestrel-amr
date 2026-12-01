#!/bin/bash
# Source ROS 2 and the Kestrel workspace for every command run in the container
# (interactive shells, `docker run kestrel-amr <cmd>`, CI smoke tests).
set -e
source "/opt/ros/${ROS_DISTRO}/setup.bash"
source /kestrel/ros2_ws/install/setup.bash
exec "$@"
