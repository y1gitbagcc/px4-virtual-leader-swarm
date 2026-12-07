#!/usr/bin/env bash
# Command in simulation: swarm_cmd.sh <id> join | leave | goto <north> <east> <altitude>
# swarm_cmd.sh <id> rth     (end the mission: everyone returns to their takeoff point and lands)
# swarm_cmd.sh <id> formation square|arrow|line | auto    (goes to the whole swarm)
# The command is published in drone <id>'s domain (10+id); the Zenoh bridge carries it to the others.
formation=""; drone_field=$1
case $2 in
  join) cmd=1; target="[0.0, 0.0, 0.0]" ;;
  leave) cmd=2; target="[0.0, 0.0, 0.0]" ;;
  goto) cmd=3; target="[$(printf '%.1f, %.1f, %.1f' "$3" "$4" "$5")]" ;;
  formation) cmd=4; target="[0.0, 0.0, 0.0]"; formation=$3; drone_field=0 ;;
  rth) cmd=6; target="[0.0, 0.0, 0.0]"; drone_field=0 ;;
  auto) cmd=5; target="[0.0, 0.0, 0.0]"; drone_field=0 ;;
  *) echo "kullanim: $0 <id> join|leave|goto <kuzey> <dogu> <irtifa> | rth | formation square|arrow|line | auto"; exit 1 ;;
esac
# formation commands are stamped: the newest stamp wins (all drones find the same result)
stamp=$(date +%s.%N)
ROS_DOMAIN_ID=$((10 + $1)) ros2 topic pub --once -w 1 /swarm/command swarm_msgs/msg/SwarmCommand \
  "{drone_id: $drone_field, command: $cmd, target: $target, formation: '$formation', stamp: $stamp}"
