# Distributed Virtual-Leader UAV Swarm (PX4 + ROS 2)

A formation-flight stack in which **every drone runs its own virtual leader (VL)**, the VLs are
exchanged over [Zenoh](https://zenoh.io/) and fused by a weighted average, and **no drone is special**:
slot assignment, formation changes, joining/leaving and failure handling are all decided locally
and converge without a coordinator.

Implemented in C++ (`rclcpp`), tested in PX4 SITL + Gazebo with 4–6 drones.

> Status: research prototype. Everything described below was flown in SITL; nothing has been flown
> on real hardware. See [Limitations](#limitations).

## Why this project

Most formation-flight demos either run one virtual leader on a ground computer (a single point of failure) or
elect a leader drone. This project asks how far one can get with **no special node at all**: every drone derives the
same leader, the same slot table and its own failsafe decision from shared, deterministic rules, and the swarm keeps
working when drones are added, removed, cut off from the network or flown by hand.

![Web UI: four drones in SITL during a formation transition](docs/gui.png)

## Idea

Classic virtual-leader formations run one VL on a ground PC. Here the VL is a **deterministic
function of the mission and a shared clock** (`VL = f(mission, t − t0)`), so every drone can compute
it by itself, and the copies agree as long as clocks agree. The copies are also published, so each
drone

* fuses all received VLs (staleness/future gating, outlier rejection, freshness-weighted mean) and
  falls back to the others when its own VL process dies;
* needs no leader election, no ground station, and no central slot allocator.

Followers command PX4 with **velocity + acceleration + yaw only** (position setpoints are `NaN`).

## Features

| Area | What it does |
|---|---|
| Virtual leader | Takeoff, hold, endless waypoint loop, yaw/velocity/acceleration profiles; same code in every drone |
| VL fusion | Separate process; median outlier gate, weighted mean, circular yaw mean; swarm-flagged VLs preferred |
| Slot assignment | Hungarian algorithm over squared distances, **leaderless** (every drone proposes the same table from the same inputs; a total order resolves conflicts); quintic smooth transitions |
| Formations | arrowhead (`ok`), line (`cizgi`), square (`kare`); switched live (last-writer-wins register gossiped by all drones) |
| Membership | Drones may leave, fly solo and rejoin at any time; new drones can be added while flying; no fixed swarm size |
| Following | Slot = leader pose + R(yaw)·offset; soft dead-band (1 m / 0.5 m) so the controller does not chatter; far-from-slot drones speed up |
| Avoidance | Min. separation 4 m: altitude split → horizontal push → 3-D closing-speed limit (cooperative, uses shared positions) |
| Failsafe | Per-drone **MDP** (108 states × 5 actions, value iteration at start-up): `CONTINUE / LAYER / HOLD / HOME / LAND` from leader availability, link quality, battery, GPS |
| End of mission | One command: every drone returns to **its own takeoff point** and lands (no PX4 RTL) |
| Shared clock | Optional `gps_time`: each drone estimates its clock offset from PX4's GNSS UTC (min-latency window, slewing), so slots stay consistent when system clocks differ. Simulated only; see [docs/CLOCK.md](docs/CLOCK.md) |
| Manual control | Gamepad/joystick drives the swarm's virtual leader as a whole (deadman, cruise mode with adjustable speed, acceleration feed-forward, altitude/geofence limits); if the GCS dies the swarm brakes and holds. See [docs/TELEOP.md](docs/TELEOP.md) |
| GUI | Dependency-free web UI with a small 3-D view: live formation change, per-drone leave/join/goto, add a drone (sim), end mission |

## Architecture

```
  one set of processes per drone (own ROS_DOMAIN_ID = 10 + id)          other drones
 ┌───────────────────────────────────────────────────────────────┐   ┌──────────────┐
 │ virtual_leader ──/swarm/vl_state──┐                             │   │              │
 │                                    ├─► zenoh-bridge-ros2dds ◄──┼───┤  same stack  │
 │ vl_fusion ◄── all VLs ─────────────┘   (/swarm/.* only)         │   │              │
 │     │ vl_fused                                                  │   └──────────────┘
 │     ▼                                                           │
 │ formation_follower ──► PX4 (velocity/accel/yaw) ◄─ MicroXRCE    │
 │   · slot table (leaderless gossip)   · avoidance                │
 │   · membership                       · failsafe MDP             │
 └───────────────────────────────────────────────────────────────┘
```

Shared topics (`/swarm/...`): `vl_state`, `drone_state` (position, velocity, membership, table hash,
formation register), `slot_table`, `command`. PX4 topics (`/fmu/...`) never leave the drone.

More detail: [docs/ARCHITECTURE.md](docs/ARCHITECTURE.md).

## Quick start (simulation)

Requirements and install steps: [docs/INSTALL.md](docs/INSTALL.md)
(ROS 2 Jazzy, PX4-Autopilot SITL v1.18 with `gz_x500`, `px4_msgs`, Micro XRCE-DDS Agent,
`zenoh-bridge-ros2dds`).

```bash
source /opt/ros/jazzy/setup.bash
source <px4_msgs workspace>/install/setup.bash
colcon build --packages-select swarm_msgs swarm
source install/setup.bash

ros2 run swarm sitl_swarm.sh          # 4 drones + web UI on http://localhost:8080 ; Ctrl+C stops all
```

A `Dockerfile` recipe is also provided ([docs/DOCKER.md](docs/DOCKER.md)). `./install_deps.sh` sets up PX4, `px4_msgs`, the XRCE agent and the zenoh bridge for you (see [docs/INSTALL.md](docs/INSTALL.md); its dependency steps are what the Docker image runs; not tried on a clean desktop install).

`ros2 run swarm gz_camera.sh` makes the Gazebo camera follow the swarm (`near`, `off` also).

Useful environment variables: `HEADLESS=0` (open the Gazebo window), `EXTRA=1` (a 5th drone waits on
the ground), `GUI_PORT`, `GUI_OPEN=0`, `PX4_DIR`, `XRCE_AGENT`, `SIM_SECONDS` (auto-stop for tests).

Commands from a terminal (the GUI does the same):

```bash
ros2 run swarm swarm_cmd.sh 3 leave                 # drone 3 leaves the swarm
ros2 run swarm swarm_cmd.sh 3 join                  # ...and rejoins
ros2 run swarm swarm_cmd.sh 3 goto 100 50 25        # solo: north 100 m, east 50 m, 25 m altitude
ros2 run swarm swarm_cmd.sh 0 formation ok          # kare | ok | cizgi
ros2 run swarm swarm_cmd.sh 0 rth                   # end mission: all drones land at their own takeoff point
```

## Tests

```bash
colcon test --packages-select swarm && colcon test-result --verbose   # 64 unit tests
```

Unit tests cover the leader (continuity, loop closure), fusion, follower law, Hungarian assignment and
slot-table convergence on replicas, avoidance (head-on, crossing, 500 random swaps, 300 random home
returns), and the failsafe policy. Fault scenarios in SITL are run with
`ros2 run swarm scenario.py <name>` (see [docs/EXPERIMENTS.md](docs/EXPERIMENTS.md)).

## Related ideas

This is an engineering prototype that combines known building blocks; it does not claim a new algorithm.

* **Virtual structure / virtual leader formations:** Lewis & Tan, *High-precision formation control of mobile robots
  using virtual structures*, Autonomous Robots, 1997; Leonard & Fiorelli, *Virtual leaders, artificial potentials and
  coordinated control of groups*, CDC 2001.
* **Optimal slot assignment:** Kuhn, *The Hungarian method for the assignment problem*, 1955.
* **Replicated state without a coordinator:** timestamped last-writer-wins registers and gossip, as in state-based CRDTs
  (Shapiro et al., *Conflict-free replicated data types*, 2011); here combined with a deterministic total order on slot tables.
* **Decentralised drone swarms:** Vásárhelyi et al., *Optimized flocking of autonomous drones in confined environments*,
  Science Robotics, 2018 (a flocking approach, in contrast to the slot-based formation here).
* **Decision making under failures:** a small MDP solved by value iteration (Bellman) is used for the failsafe policy.

## What was verified in SITL

* 4-drone formation flight, live formation changes, simultaneous takeoff after staggered arming
* Leaderless slot table: one drone's follower process killed mid-flight, concurrent formation change + leave, rejoin — all live drones agreed on the same table every time
* Leave / solo / goto / rejoin, a late drone joining, drones added at runtime
* Avoidance: Gazebo ground-truth minimum separation ≥ 5 m in forced slot-swap tests
* Network faults (receiver-side injection): 2\|2 and 3\|1 partitions with heal (no collisions, automatic rejoin), 0.5–2 s delay, 30–90 % loss
* Failsafe: link cut (rejoin after 12–35 s cut; home after >60 s), low battery (only that drone returns), GPS failure (lands in place), VL process lost (holds, then returns home)
* End-of-mission: every drone lands within ~0.2 m of its own takeoff point

## Limitations

* Simulation only; no real-hardware flight, real GNSS time (the clock estimator is verified in SITL with a simulated GNSS time source, because Gazebo reports none) or real network (tests use a localhost Zenoh mesh).
* No authentication/encryption on `/swarm/*`; the GUI listens on localhost only.
* Slot-table agreement is eventual (gossip + total order) with quorum-gated changes, not a proven consensus protocol; tested with 2|2 and 3|1 splits, delay up to 2 s and loss up to 90 %, but not on a real network.
* Avoidance is cooperative: it only sees positions that other drones publish; no onboard sensing, geofence or terrain.
* Manual control is one-way (no resume of the autonomous loop) and was tested in SITL only (synthetic joystick stream and a short hand-flown run with a real gamepad).
* Mission is a fixed waypoint loop from `config/mission.yaml`; no in-flight mission upload or payload interface.
* Failsafe rewards and transition probabilities are hand-chosen, not tuned.
* Tested with up to 6 drones.
* Code comments, docs and the web UI are English; runtime log messages and flight-state names are Turkish (the scenario scripts parse some log lines). Formation names on the command line are `kare` (square), `ok` (arrowhead) and `cizgi` (line).

## Repository layout

```
src/swarm_msgs/   VlState, FusedLeader, DroneState, SlotTable, SwarmCommand, TeleopRef
src/swarm/
  include/, src/  core library (leader, fusion, follower, formation, membership, avoidance, homing, failsafe)
                  + nodes: virtual_leader, vl_fusion, formation_follower
  config/         mission.yaml, zenoh_bridge.json5
  launch/         drone.launch.py
  scripts/        sitl_swarm.sh, gz_camera.sh, sitl_add_drone.sh, swarm_cmd.sh, swarm_gui.py, scenario.py, teleop_gcs.py, sim_gnss_time.py
  gui/            index.html (web UI)
  test/           gtest unit tests
docs/             INSTALL, ARCHITECTURE, EXPERIMENTS, TELEOP, CLOCK, DOCKER
Dockerfile        build recipe, docker-entrypoint.sh
install_deps.sh   one-command dependency setup + build (dependency steps verified in the Docker build)
```

## Author

**Hüseyin Yiğit Bağcı** · [hy.bagci@gmail.com](mailto:hy.bagci@gmail.com) · [LinkedIn](https://www.linkedin.com/in/h%C3%BCseyin-yi%C4%9Fit-ba%C4%9Fc%C4%B1-687180221)

## License

Apache-2.0, see [LICENSE](LICENSE).
