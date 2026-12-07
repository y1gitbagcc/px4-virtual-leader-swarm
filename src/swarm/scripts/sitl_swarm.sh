#!/usr/bin/env bash
# PX4 SITL with 4 drones (+ a 5th waiting on the ground with EXTRA=1), Gazebo "default" world. Each drone: own ROS_DOMAIN_ID (10+id) + Zenoh bridge.
# Usage: sitl_swarm.sh [run_directory]      Ctrl+C stops everything.
# SWAP="1:2 3:4" SWAP_TIME=65 : avoidance test, the pairs swap slots at this time (deliberate conflict).
# GUI_PORT=8080 (default), GUI_OPEN=0: do not open the browser automatically.
# SIM_SECONDS=<s>: (tests only) if given it stops after that time; otherwise it runs until Ctrl+C.
# EXTRA_POSE="east,north": ground position of the 5th drone.
# To add a drone while running: "Add drone" in the UI or sitl_add_drone.sh <id> <run_directory>.
# EXTRA=1: the 5th drone waits on the ground; "swarm_cmd.sh 5 join" brings it in.
# HEADLESS=0 opens the Gazebo window. The px4_msgs workspace and swarm_ws must be sourced first.
# PX4 parameters are kept in the run directory; the normal SITL settings are untouched.
# NAV_DLL_ACT=0 only in this simulation: so that arming works without a ground station.
RUN=${1:-/tmp/swarm_sitl}
PX4=${PX4_DIR:-$HOME/PX4-Autopilot}/build/px4_sitl_default
AGENT=${XRCE_AGENT:-$(command -v MicroXRCEAgent)}   # if not on PATH: XRCE_AGENT=<path>
[ -x "$AGENT" ] || { echo "MicroXRCEAgent bulunamadi (XRCE_AGENT=<yol> verin)"; exit 1; }
[ -x "$PX4/bin/px4" ] || { echo "PX4 SITL yok: $PX4/bin/px4 (PX4_DIR=<PX4-Autopilot klasoru> verin)"; exit 1; }
SHARE=$(ros2 pkg prefix swarm)/share/swarm
EAST=(-12 -4 4 12 22)         # ground layout (m)
POSE=()
for e in "${EAST[@]}"; do POSE+=("$e,0"); done
[ -n "${EXTRA_POSE:-}" ] && POSE[4]=$EXTRA_POSE   # "east,north" position of the 5th drone
N=$((4 + ${EXTRA:-0}))
if [ "${HEADLESS:-1}" = 1 ]; then export HEADLESS=1; else unset HEADLESS; fi
export ROS_AUTOMATIC_DISCOVERY_RANGE=SUBNET
# My own Gazebo "partition": so it does not mix with another Gazebo (another project) running on the same computer.
# Otherwise PX4 connects to another world and the models spawn inside it.
export GZ_PARTITION="${GZ_PARTITION:-swarm_sim}"
mkdir -p "$RUN"
# Drone folders and logs left from earlier runs: otherwise the new drone numbers shift
rm -rf "$RUN"/px4_* "$RUN"/drone_*.log "$RUN"/zenoh_*.log "$RUN/pids"
# settings shared with sitl_add_drone.sh and the UI's "Add drone" button
cat >"$RUN/swarm.env" <<ENV
PX4=$PX4
SHARE=$SHARE
HEADLESS=${HEADLESS:-0}
GZ_PARTITION=$GZ_PARTITION
INITIAL_IDS=[1,2,3,4]
ENV
pids=()
stop() {
  trap - INT TERM EXIT
  extra=$(cat "$RUN/pids" 2>/dev/null)   # drones added later
  for p in "${pids[@]}" $extra; do kill -INT -- "-$p" 2>/dev/null; done
  sleep 3
  for p in "${pids[@]}" $extra; do kill -9 -- "-$p" 2>/dev/null; done
}
trap stop INT TERM EXIT

setsid "$AGENT" udp4 -p 8888 >"$RUN/agent.log" 2>&1 & pids+=($!)
for i in $(seq 0 $((N - 1))); do
  dir=$RUN/px4_$i; rm -rf "$dir"; mkdir -p "$dir"; cp "$PX4/gz_env.sh" "$dir/"
  standalone=(); [ "$i" -gt 0 ] && standalone=(PX4_GZ_STANDALONE=1)
  (cd "$dir" && exec setsid env "${standalone[@]}" ROS_DOMAIN_ID=$((11 + i)) PX4_UXRCE_DDS_NS= \
    PX4_PARAM_NAV_DLL_ACT=0 PX4_SYS_AUTOSTART=4001 PX4_SIM_MODEL=gz_x500 PX4_GZ_WORLD=default \
    PX4_GZ_MODEL_POSE="${POSE[$i]}" "$PX4/bin/px4" -i "$i" -d "$PX4/etc" >"$RUN/px4_$i.log" 2>&1) &
  pids+=($!)
  sleep $((i == 0 ? 12 : 4))
done

peers=()
for id in $(seq 1 "$N"); do
  setsid zenoh-bridge-ros2dds peer -c "$SHARE/config/zenoh_bridge.json5" -d $((10 + id)) \
    --no-multicast-scouting -l "tcp/127.0.0.1:$((7450 + id))" "${peers[@]}" >"$RUN/zenoh_$id.log" 2>&1 &
  pids+=($!)
  peers+=(-e "tcp/127.0.0.1:$((7450 + id))")
done
# UI: its own domain (10) + Zenoh bridge; reachable only from this computer
setsid zenoh-bridge-ros2dds peer -c "$SHARE/config/zenoh_bridge.json5" -d 10 \
  --no-multicast-scouting -l "tcp/127.0.0.1:7450" "${peers[@]}" >"$RUN/zenoh_gui.log" 2>&1 &
pids+=($!)
ROS_DOMAIN_ID=10 setsid ros2 run swarm swarm_gui.py --host "${GUI_HOST:-127.0.0.1}" --port "${GUI_PORT:-8080}" --sim-run-dir "$RUN" >"$RUN/gui.log" 2>&1 &
pids+=($!)
echo "Arayuz: http://localhost:${GUI_PORT:-8080}"
if [ "${GUI_OPEN:-1}" = 1 ] && [ -n "${DISPLAY:-}" ]; then (sleep 4; xdg-open "http://localhost:${GUI_PORT:-8080}" >/dev/null 2>&1 &) ; fi
echo "PX4 EKF'lerin oturmasi bekleniyor..."
sleep 25

T0=$(( $(date +%s) + 25 )).0
echo "kalkis: 25 s sonra (t0=$T0)"
declare -A swap
for pair in ${SWAP:-}; do swap[${pair%:*}]=${pair#*:}; swap[${pair#*:}]=${pair%:*}; done
for id in $(seq 1 "$N"); do
  start=$T0; [ "$id" -gt 4 ] && start=0.0   # late arrivals learn t0 from the others
  if [ "${GPS_TIME:-0}" = 1 ]; then   # SITL GNSS does not provide UTC: a fake GNSS publisher supplies the real UTC
    ROS_DOMAIN_ID=$((10 + id)) setsid ros2 run swarm sim_gnss_time.py >"$RUN/gnss_$id.log" 2>&1 &
    pids+=($!)
  fi
  ROS_DOMAIN_ID=$((10 + id)) setsid ros2 launch swarm drone.launch.py drone_id:="$id" t0:="$start" \
    gps_time:="$([ "${GPS_TIME:-0}" = 1 ] && echo true || echo false)" fly:=true auto_arm:=true "swarm_ids:=[1,2,3,4]" \
    test_swap_with:="${swap[$id]:-0}" test_swap_time:="${SWAP_TIME:-65}" >"$RUN/drone_$id.log" 2>&1 &
  pids+=($!)
done
# The mission does not depend on time: it runs until Ctrl+C. SIM_SECONDS=<s> is for tests only and stops after that time.
# (The old "DURATION" variable is DELIBERATELY ignored: old shell definitions set it to 420.)
if [ -n "${SIM_SECONDS:-}" ]; then
  sleep "$SIM_SECONDS"
else
  echo "Calisiyor. Kapatmak icin Ctrl+C."
  sleep infinity &
  wait $!
fi
