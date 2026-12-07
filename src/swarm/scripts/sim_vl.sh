#!/usr/bin/env bash
# N "drones" on one computer: each with its own ROS_DOMAIN_ID (10+id) and its own Zenoh bridge.
# Usage: sim_vl.sh [number_of_drones] [seconds_until_takeoff]     Ctrl+C stops everything.
# First: source ~/swarm_ws/install/setup.bash
N=${1:-4}
DELAY=${2:-10}
SHARE=$(ros2 pkg prefix swarm)/share/swarm
T0=$(( $(date +%s) + DELAY )).0
# With LOCALHOST the bridge (CycloneDDS) cannot see the nodes (FastDDS), hence SUBNET.
export ROS_AUTOMATIC_DISCOVERY_RANGE=SUBNET
trap 'trap - INT TERM EXIT; kill 0' INT TERM EXIT
peers=()
for id in $(seq 1 "$N"); do
  zenoh-bridge-ros2dds peer -c "$SHARE/config/zenoh_bridge.json5" -d $((10 + id)) \
    --no-multicast-scouting -l "tcp/127.0.0.1:$((7450 + id))" "${peers[@]}" >"${ZENOH_LOG_DIR:-/tmp}/zenoh_$id.log" 2>&1 &
  peers+=(-e "tcp/127.0.0.1:$((7450 + id))")
  ROS_DOMAIN_ID=$((10 + id)) ros2 launch swarm drone.launch.py drone_id:="$id" t0:="$T0" &
done
wait
