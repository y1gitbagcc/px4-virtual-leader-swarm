#!/usr/bin/env bash
# Makes the Gazebo window's camera follow a drone, so it does not have to be steered by hand.
#   gz_camera.sh              # wide shot: the whole 4-drone formation, from behind drone 1
#   gz_camera.sh near [id]    # close-up behind drone <id> (default 1)
#   gz_camera.sh off          # free camera again
# The offset is in the drone's body frame, so the camera turns with the swarm's heading.
export GZ_PARTITION="${GZ_PARTITION:-swarm_sim}"
mode=${1:-wide}
id=${2:-1}

call() { gz service -s "$1" --reqtype "$2" --reptype gz.msgs.Boolean --timeout 3000 --req "$3" >/dev/null; }

case $mode in
  wide) target="x500_$((id - 1))"; offset='x: -19, y: -5, z: 8' ;;
  near) target="x500_$((id - 1))"; offset='x: -4, y: -1.5, z: 1.5' ;;
  off)  call /gui/follow gz.msgs.StringMsg 'data: ""'; exit ;;
  *)    echo "usage: gz_camera.sh [wide|near|off] [drone id]"; exit 1 ;;
esac
call /gui/follow gz.msgs.StringMsg "data: \"$target\""
call /gui/follow/offset gz.msgs.Vector3d "$offset"
