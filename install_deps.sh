#!/usr/bin/env bash
# One-command setup of everything the simulation needs, then builds this workspace.
# Idempotent: steps whose result already exists are skipped.
#
#   ./install_deps.sh            # installs into ~/PX4-Autopilot and ~/uav_ws, builds ./install
#
# Assumes Ubuntu 24.04 with ROS 2 Jazzy already installed (https://docs.ros.org/en/jazzy/Installation.html).
# Needs sudo for apt. Takes a while (PX4 build, Micro XRCE-DDS Agent build).
# NOTE: written from the versions the author runs; the PX4 / px4_msgs pins below must match each other.
set -euo pipefail

PX4_DIR=${PX4_DIR:-$HOME/PX4-Autopilot}
UAV_WS=${UAV_WS:-$HOME/uav_ws}
PX4_REF=${PX4_REF:-e1c28e2755}              # PX4-Autopilot commit (v1.18 development line)
PX4_MSGS_REF=${PX4_MSGS_REF:-7f7ebd2}       # px4_msgs commit that matches PX4_REF
XRCE_REF=${XRCE_REF:-v2.4.3}                # Micro-XRCE-DDS-Agent
ZENOH_VERSION=${ZENOH_VERSION:-1.10.2}      # zenoh-bridge-ros2dds
HERE=$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)

SUDO=sudo; [ "$(id -u)" = 0 ] && SUDO=""
SKIP_BUILD=${SKIP_BUILD:-0}        # 1: dependencies only (used by the Dockerfile)

say() { printf '\n== %s\n' "$*"; }

[ -f /opt/ros/jazzy/setup.bash ] || { echo "ROS 2 Jazzy not found in /opt/ros/jazzy"; exit 1; }
[ "$(uname -m)" = x86_64 ] || { echo "the zenoh download below is for x86_64; install zenoh-bridge-ros2dds manually"; exit 1; }

say "apt packages"
$SUDO apt-get update
$SUDO apt-get install -y git curl wget unzip lsb-release gnupg python3-colcon-common-extensions python3-rosdep \
  ros-jazzy-joy ros-jazzy-sensor-msgs libasio-dev libtinyxml2-dev

say "PX4-Autopilot ($PX4_REF)"
if [ ! -d "$PX4_DIR/.git" ]; then git clone https://github.com/PX4/PX4-Autopilot.git --recursive "$PX4_DIR"; fi
git -C "$PX4_DIR" fetch --quiet origin || true
git -C "$PX4_DIR" checkout "$PX4_REF"
git -C "$PX4_DIR" submodule update --init --recursive
if [ ! -d "$PX4_DIR/build/px4_sitl_default" ]; then
  (cd "$PX4_DIR" && bash ./Tools/setup/ubuntu.sh --no-nuttx && make px4_sitl_default)
fi

say "px4_msgs ($PX4_MSGS_REF) and Micro XRCE-DDS Agent ($XRCE_REF) in $UAV_WS"
mkdir -p "$UAV_WS/src" && cd "$UAV_WS/src"
if [ ! -d px4_msgs ]; then git clone https://github.com/PX4/px4_msgs.git; fi
git -C px4_msgs checkout "$PX4_MSGS_REF"
if [ ! -d Micro-XRCE-DDS-Agent ]; then git clone https://github.com/eProsima/Micro-XRCE-DDS-Agent.git; fi
git -C Micro-XRCE-DDS-Agent checkout "$XRCE_REF"
if [ ! -f "$UAV_WS/install/setup.bash" ]; then
  (cd "$UAV_WS" && set +u && source /opt/ros/jazzy/setup.bash && colcon build)   # ROS setup files break under set -u
fi

say "zenoh-bridge-ros2dds $ZENOH_VERSION"
if ! command -v zenoh-bridge-ros2dds >/dev/null; then
  tmp=$(mktemp -d)
  curl -fL -o "$tmp/z.zip" "https://github.com/eclipse-zenoh/zenoh-plugin-ros2dds/releases/download/$ZENOH_VERSION/zenoh-plugin-ros2dds-$ZENOH_VERSION-x86_64-unknown-linux-gnu-standalone.zip"
  mkdir -p "$HOME/.local/bin" && unzip -o "$tmp/z.zip" zenoh-bridge-ros2dds -d "$HOME/.local/bin"
  chmod +x "$HOME/.local/bin/zenoh-bridge-ros2dds"
  rm -rf "$tmp"
  case ":$PATH:" in *":$HOME/.local/bin:"*) ;; *) echo "add \$HOME/.local/bin to PATH";; esac
fi

[ "$SKIP_BUILD" = 1 ] && { echo "dependencies done"; exit 0; }

say "build and test this workspace"
cd "$HERE"
set +u; source /opt/ros/jazzy/setup.bash; source "$UAV_WS/install/setup.bash"; set -u
colcon build --packages-select swarm_msgs swarm
colcon test --packages-select swarm && colcon test-result --verbose | tail -3

cat <<MSG

Done. Start the simulation with:
  source /opt/ros/jazzy/setup.bash && source $UAV_WS/install/setup.bash && source $HERE/install/setup.bash
  PX4_DIR=$PX4_DIR ros2 run swarm sitl_swarm.sh        # web UI: http://localhost:8080
MSG
