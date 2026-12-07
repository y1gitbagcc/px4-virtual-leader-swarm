# Manual control of the whole swarm (gamepad / joystick)

The operator drives the swarm's **virtual leader**; every drone keeps following its slot, so the formation moves
and turns as one body (stick yaw rotates the whole formation around the leader).

```
gamepad ─► joy_node ─► teleop_gcs.py ──/swarm/teleop_ref──► zenoh ──► every drone's virtual_leader ─► fusion ─► followers
                       (integrates the reference,                       (follows the reference, brakes to a stop
                        limits, geofence)                                if it stops arriving)
```

## Run

```bash
# terminal 1: simulation (or the real swarm)
ros2 run swarm sitl_swarm.sh
# terminal 2: gamepad (GCS domain = 10)
ROS_AUTOMATIC_DISCOVERY_RANGE=SUBNET ROS_DOMAIN_ID=10 ros2 run joy joy_node
# terminal 3: teleop
ROS_AUTOMATIC_DISCOVERY_RANGE=SUBNET ROS_DOMAIN_ID=10 ros2 run swarm teleop_gcs.py
```

1. Wait until the swarm is airborne in formation.
2. Press **Start** (button 7) once: manual mode turns on, the reference starts from the current leader.
3. Hold **LB** (button 4, the *deadman*) and use the sticks:
   left stick = forward / right (relative to the formation heading), right stick = climb (vertical) and yaw.
4. Release LB: the leader brakes to a stop (1 m/s²) and holds.
5. **End mission** (GUI / `swarm_cmd.sh 0 rth`) still works in any mode: every drone returns to its own takeoff point.

## Controls

| Input | Action |
|---|---|
| **Start** | manual mode on (once) |
| **LB** (hold) | deadman: the sticks steer only while it is held |
| Left stick | forward / sideways (not in cruise: sideways only) |
| Right stick | climb (vertical), yaw (horizontal) |
| **D-pad up/down** | speed limit ±1 m/s (1–10 m/s); **in cruise: cruise speed ±0.5 m/s** |
| **RT** (hold) | stronger acceleration/braking: 1 → 3 m/s² |
| **A** | cruise on/off: the leader keeps the set speed along the formation heading with no button held; sticks only steer, D-pad sets the speed |
| **B** | leave cruise and brake |

The reference includes its acceleration, which the followers pass to PX4 as feed-forward, so speed changes do not lag.
Yaw is limited at high speed so that the outer drones (speed + yaw rate × radius) stay under the follower limit (11 m/s).
A drone limit of 12 m/s matches PX4's default `MPC_XY_VEL_MAX`.

## Safety

* Motion only while the deadman is held (except cruise, which continues until **B**, the geofence or a GCS loss); a stale `/joy` (> 0.5 s) counts as released.
* Speed limit 5 m/s by default (D-pad up to 10), climb 1.5 m/s, yaw rate 0.3 rad/s, accelerations 1 / 0.8 m/s² / 0.4 rad/s² (parameters).
* Leader altitude limited to 15–100 m; geofence radius 600 m around the mission origin (the leader cannot leave it).
* If `teleop_gcs.py` or the link dies, every virtual leader decelerates to a stop within ≈ 1.3 s and holds position.
* Manual mode is one-way: there is no "resume mission" (the autonomous loop is a function of time and would jump).
  Hold, switch formation, or end the mission.

## Mapping

Defaults suit an Xbox-style pad under `joy_node` (axes 0/1 left stick, 3/4 right stick; buttons 4 = LB, 7 = Start).
Check your device with `ros2 topic echo /joy` and override with parameters, e.g.

```bash
ros2 run swarm teleop_gcs.py --ros-args -p axis_forward:=1 -p axis_right:=0 -p axis_up:=4 -p axis_yaw:=3 \
  -p sign_right:=-1.0 -p button_deadman:=4 -p button_enable:=7 -p frame:=body
```

Other parameters: `deadzone`, `max_speed`, `max_climb`, `max_yaw_rate`, `accel`, `accel_z`, `yaw_accel`,
`min_altitude`, `max_altitude`, `max_radius`.

## Tested

`ros2 run swarm scenario.py manual` drives the swarm with a synthetic `/joy` stream in SITL: 15 s of full forward stick
(leader moved 59 m at ≤ 5 m/s), 10 s of yaw (formation rotated ≈ 150°), release (held position), GCS process killed
while moving (leader stopped, 0 m drift), then end mission. Gazebo minimum separation 8.9 m. A real gamepad has not
been tested with it yet.
