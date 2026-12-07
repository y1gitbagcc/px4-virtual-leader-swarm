#!/usr/bin/env bash
# Sources the workspaces, then runs the given command (default: the 4-drone SITL).
set -e
source /opt/ros/jazzy/setup.bash
source "$HOME/uav_ws/install/setup.bash"
source "$HOME/swarm_ws/install/setup.bash"
exec "$@"
