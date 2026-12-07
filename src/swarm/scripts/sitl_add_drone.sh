#!/usr/bin/env bash
# Adds a new PX4 SITL drone to a running simulation (waits on the ground; joins the swarm with the "join" command).
# Usage: sitl_add_drone.sh <drone_id> <run_directory> [east,north]
# <run_directory>: the directory used by sitl_swarm.sh (contains swarm.env).
id=$1; RUN=$2
[[ $id =~ ^[0-9]+$ ]] && [ "$id" -ge 2 ] && [ "$id" -le 90 ] || { echo "drone id must be 2..90"; exit 1; }
[ -f "$RUN/swarm.env" ] || { echo "$RUN/swarm.env not found (is the simulation running?)"; exit 1; }
source "$RUN/swarm.env"
export GZ_PARTITION
i=$((id - 1)); dir=$RUN/px4_$i
[ -e "$dir" ] && { echo "drone $id already exists"; exit 1; }
pose=${3:-$((-12 + 8 * i)),0}          # a row on the ground, 8 m apart
export ROS_AUTOMATIC_DISCOVERY_RANGE=SUBNET
if [ "$HEADLESS" = 1 ]; then export HEADLESS=1; else unset HEADLESS; fi
mkdir -p "$dir"; cp "$PX4/gz_env.sh" "$dir/"
(cd "$dir" && exec setsid env PX4_GZ_STANDALONE=1 ROS_DOMAIN_ID=$((10 + id)) PX4_UXRCE_DDS_NS= \
  PX4_PARAM_NAV_DLL_ACT=0 PX4_SYS_AUTOSTART=4001 PX4_SIM_MODEL=gz_x500 PX4_GZ_WORLD=default \
  PX4_GZ_MODEL_POSE="$pose" "$PX4/bin/px4" -i "$i" -d "$PX4/etc" >"$RUN/px4_$i.log" 2>&1) &
echo $! >>"$RUN/pids"
sleep 6
peers=(-e tcp/127.0.0.1:7450)           # UI bridge
for p in $(seq 1 $((id - 1))); do peers+=(-e "tcp/127.0.0.1:$((7450 + p))"); done
setsid zenoh-bridge-ros2dds peer -c "$SHARE/config/zenoh_bridge.json5" -d $((10 + id)) \
  --no-multicast-scouting -l "tcp/127.0.0.1:$((7450 + id))" "${peers[@]}" >"$RUN/zenoh_$id.log" 2>&1 &
echo $! >>"$RUN/pids"
# t0 is not given: it learns it from the neighbours flying the same mission. It waits on the ground because it is not on the takeoff list.
ROS_DOMAIN_ID=$((10 + id)) setsid ros2 launch swarm drone.launch.py drone_id:="$id" t0:=0.0 \
  fly:=true auto_arm:=true "swarm_ids:=$INITIAL_IDS" >"$RUN/drone_$id.log" 2>&1 &
echo $! >>"$RUN/pids"
echo "drone $id started ($pose)"
