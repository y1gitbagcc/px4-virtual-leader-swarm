# Architecture

## Processes per drone

| Process | Role |
|---|---|
| `virtual_leader` | Computes the VL `f(mission, t − t0)` and publishes it on `/swarm/vl_state`. Learns `t0` from peers if not given. Flags its VL as "swarm" while the drone is a settled member. |
| `vl_fusion` | Subscribes to all VLs (own + received). Drops stale/future samples, extrapolates to *now*, applies a median outlier gate (position 2 m, velocity 1.5 m/s, yaw 0.35 rad), then publishes the weighted mean (`vl_fused`). Uses swarm-flagged VLs only if any exist (so a joiner references the swarm, not a lone drone). |
| `formation_follower` | The flight node. State machine, slot tracking, avoidance, membership, failsafe, PX4 interface. Sends **velocity + acceleration + yaw** only. |
| `teleop_gcs.py` (GCS side, optional) | Integrates a gamepad into a reference leader state and publishes `/swarm/teleop_ref`. See [TELEOP.md](TELEOP.md). |
| `zenoh-bridge-ros2dds` | Forwards only `/swarm/.*` between drones. |
| PX4 SITL + Micro XRCE-DDS Agent | The vehicle. `/fmu/*` topics stay local. |

Each drone lives in its own ROS domain (`10 + id`); the only connection between drones is Zenoh.

## Web UI

`swarm_gui.py` is not part of any drone and never touches PX4 or Gazebo: it only sees what the drones
publish on `/swarm/*`. In simulation `sitl_swarm.sh` starts it in its own ROS domain (10) with its own
Zenoh bridge (`tcp/127.0.0.1:7450`), peered with the drones' bridges.

```
browser  <--HTTP, 127.0.0.1:8080-->  swarm_gui.py  <--ROS 2 (domain 10)-->  Zenoh bridge  <--/swarm/*-->  drones
```

* It subscribes to `/swarm/drone_state`, `/swarm/vl_state` and `/swarm/slot_table`, and publishes
  `/swarm/command`.
* `GET /events`: server-sent events, a snapshot of the swarm about 10 times a second (`GET /state`: one snapshot).
* `POST /api/command`: `join`, `leave`, `goto`, `formation`, `return_home`, sent on as a `SwarmCommand`.
* `POST /api/add_drone` (simulation only, needs `--sim-run-dir`): runs `sitl_add_drone.sh`.
* Requests with a foreign `Host` header are refused, and every `POST` needs the `X-Swarm-GUI: 1` header.

## Virtual leader

The leader trajectory is a pure function of the mission file and time since `t0`: vertical takeoff,
hold, then an endless loop through the waypoints (closing at the origin) with trapezoidal yaw/velocity
profiles. Because it is deterministic, every drone computes the same VL from the same `t0`; the
published copies let drones detect and reject a faulty one.

## Time base

Everything time-dependent (`t − t0`, message ages, slot-table `apply_time`, the formation register) uses
`SwarmClock` (`include/swarm/swarm_clock.hpp`), shared by the three nodes of a drone. By default it is the system
clock; with `gps_time:=true` it adds an offset estimated from PX4's GNSS UTC (`clock_offset.hpp`: minimum-latency
window, slewing, step on jumps) and reports `clock_synced` from the lock state. Timestamps sent to PX4 keep the raw
system clock. Details and the SITL result: [CLOCK.md](CLOCK.md).

## Manual control

While a gamepad drives the swarm, `virtual_leader` replaces `f(mission, t − t0)` by the reference from
`/swarm/teleop_ref` (position, velocity, acceleration, yaw; extrapolated for 0.3 s, then braked to a stop in 1 s if the
stream stops). Fusion, slot assignment, followers, avoidance and failsafe are unchanged, so the formation moves and turns
as a whole. The switch is one-way until the mission ends. See [TELEOP.md](TELEOP.md).

## Following

`slot = leader position + R(yaw) · offset`; commanded velocity = leader velocity + ω × r (formation
rotation) + slot-offset velocity (+ feed-forward acceleration) + Kp · max(0, |e| − deadband). The
dead-band (1 m horizontal, 0.5 m vertical) prevents chatter; the correction is capped (3 m/s) so a far
drone speeds up smoothly.

## Slot table (leaderless)

* `formation_offsets` generates slots for `arrow`, `line`, `square` and any N.
* `hungarian` assigns drones to slots minimising squared distance; `make_table` produces `id → slot`.
* **No coordinator.** Every flying drone computes the same proposal from the same inputs (membership
  broadcasts, the joiner's frozen offset, the formation register, the current table). Conflicts are
  resolved by a total order: higher version, then earlier `apply_time`, then smaller content hash.
  `apply_time` is quantised to 0.5 s so concurrent observers pick the same value.
* Every drone gossips the table it knows at 2 Hz, so a drone that missed a message catches up.
* Tables take effect at `apply_time` (2 s lead) and drones glide between slots with a quintic
  smooth-step (12 s) — zero velocity/acceleration at both ends.
* The formation choice is a timestamped last-writer-wins register carried in `DroneState`.
* A drone silent for 30 s loses its slot; it can rejoin automatically after the link returns.
* **Quorum:** a drone that cannot hear a strict majority of the table's members treats the link as lost (failsafe `LAYER`, no table proposals), so a network split cannot produce two diverging tables that put drones on the same slots.

## Membership

`SOLO → JOINING → MEMBER → LEAVING → SOLO`. A joiner climbs above the formation, freezes its offset
(0.5 m rounded, so every drone computes the same assignment), receives a slot, and descends into it.
A member only contributes its VL to the swarm reference after it settled in its slot.

## Avoidance

Cooperative, from shared positions/velocities of all known drones (members or not):

1. **Altitude split** if the predicted horizontal CPA < 5.5 m within 5 s and |dz| < 4.8 m; layer 2.5 m,
   direction by the existing vertical order, else lower ID goes up; released at h > 8 m or dz > 10 m.
2. **Horizontal push** within 7 m (≤ 3 m/s, slightly biased to the right to break head-on symmetry).
3. **3-D closing-speed limit** `0.8 · (d − 4.8)`: the final safety layer.

A climbing drone also checks that the column above it is clear.

## Failsafe MDP

Per-drone, solved at start-up (value iteration, γ = 0.95, 1 step = 1 s).

* **State (108):** leader sources {0, 1, 2+} × link {none, some, all peers fresh} × battery {ok, low <40 %,
  critical <25 %} × GPS {ok, bad} × "degraded for ≥ 60 s" {no, yes}. Each level changes only after being
  stable for 2 s.
* **Actions:** `CONTINUE`, `LAYER` (keep following the VL horizontally, climb/descend to the drone's own
  altitude layer — deconfliction without comms), `HOLD` (leave the swarm and hover), `HOME` (return to its own
  takeoff point; **local**, not broadcast), `LAND` (land here). `HOME` and `LAND` are irreversible.
* Rewards, switching cost and transition probabilities are in `src/failsafe.cpp`.

## End of mission

`RETURN_HOME` (from the GUI/CLI) is broadcast; every drone (member, solo or joining) climbs vertically to
its own layer (`takeoff_alt + 8 + 6·(id − 1)` m), flies over its own takeoff point and lands. Not formation-
based, no PX4 RTL.

## Messages

`VlState`, `FusedLeader`, `DroneState`, `SlotTable`, `SwarmCommand`, `TeleopRef` in `src/swarm_msgs/msg`.
