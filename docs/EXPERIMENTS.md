# Experiments (PX4 SITL)

All scenarios start their own 4-drone simulation (`HEADLESS=1`, Gazebo `default` world, takeoff altitude 20 m,
square formation, spacing 10 m) and inject the fault after the swarm is airborne:

```bash
ros2 run swarm scenario.py <follower_crash|link_cut|battery|gps_fail|leader_lost|end_mission|partition|partition_31|delay|loss|manual|clock> [--cut 35] [--out DIR]
```

Each run writes `scenario.log` in `--out` (default `/tmp/swarm_scenario_<name>`) with a status line every 5 s,
the minimum separation measured two ways, and the failsafe/membership events of every drone.

* **GUI data**: minimum separation computed from the positions the drones publish (extrapolated, ~10 Hz).
* **Gazebo truth**: minimum pairwise distance of the `x500_*` models from the Gazebo pose topic (~3 Hz sampling),
  airborne drones only.

## Results

Single runs, not statistics. Times are from the moment of injection.

| Scenario | Fault | Observed behaviour |
|---|---|---|
| `follower_crash` | drone 1's follower process killed; then `arrow`, concurrent `line` + drone 3 leaves, drone 3 rejoins, `square` | Remaining drones kept flying and kept agreeing on the slot table (all live drones reported the same table version/hash throughout; versions v1 → v6). Concurrent formation change + leave resolved to one table. |
| `link_cut` 12 s / 26 s | drone 3's Zenoh bridge frozen, then resumed | `LAYER` after ~3 s (drone climbs to its own altitude layer, keeps following the VL), back to `CONTINUE` ≈ 2 s after the link returned; table unchanged; slot error back to ~1 m within ~25 s. |
| `link_cut` 35 s | same | Other drones released the silent drone's slot after 30 s (table v2). When the link returned the drone noticed it had no slot, rejoined automatically (JOINING → MEMBER, table v3), ~25 s to settle. |
| `link_cut` > 60 s | same | `HOME`: the drone lands at its own takeoff point (irreversible). |
| `battery` | drone 2's battery drained at 5 %/s | Only drone 2 chose `HOME` (at the "low" level) and landed; the others stayed in formation (table v2, 3 drones). |
| `gps_fail` | drone 4 reports GPS failure | `LAND` ≈ 2 s after the fault (debounce); landed in place in ~23 s; others unaffected. |
| `leader_lost` | drone 2's `vl_fusion` process killed | `HOLD` after ~3 s (hover, leaves the formation); after 60 s `HOME` (climbs to its own layer, returns to its takeoff point). Others unaffected. |
| `partition` (2\|2, 35 s) | messages between {1,2} and {3,4} dropped; `arrow` commanded during the split | Nobody has a quorum → every drone goes to its own altitude layer and stops proposing tables; min separation 9.9 m (Gazebo). After the heal all drones returned to `CONTINUE`, the deferred `arrow` formation was adopted (table v2) and everyone was in slot ≈ 25 s later. A split that lasts > 60 s ends with every drone returning home (no quorum = `HOME`). |
| `partition_31` (3\|1, 35 s) | {1,2,3} \| {4} | The majority changed formation and released drone 4's slot (tables v2, v3) and kept flying; drone 4 climbed to its layer, then **rejoined automatically** after the heal (table v4). Min separation 7.2 m (Gazebo). |
| `delay` | every incoming `/swarm` message delayed 0.5 / 1 / 2 s | No failsafe triggered. Max slot error 1.5 / 2.9 / 3.9 m; min separation ≥ 8.8 m. |
| `loss` | every incoming `/swarm` message dropped with p = 0.3 / 0.6 / 0.9 | No failsafe triggered, tables stayed consistent. Max slot error ≤ 1.7 m; min separation ≥ 9.0 m. |
| `manual` | synthetic gamepad stream (`/joy`): forward, yaw, release, GCS process killed while moving | Leader moved 59 m in 15 s (≤ 5 m/s); formation rotated ≈ 150° in 10 s; held position on release; after the GCS crash the leader stopped (0 m drift); formation intact (slot error ≤ 2.3 m); Gazebo min separation 8.9 m. See [TELEOP.md](TELEOP.md). |
| `clock` | one drone's clock shifted by −1.5 s (with and without `--gps-time`) | Without correction: slot error 8.1 m, min separation 5.4 m. With the GNSS clock estimator: 1.4 m / 9.2 m; estimator found +1.480 s. See [CLOCK.md](CLOCK.md). |
| `end_mission` | "end mission" command | Every drone landed 0.12–0.24 m from its own takeoff point. |

Minimum separation observed (Gazebo truth): 7.7 m (link cut + GPS failure run), 8.0 m (leader lost),
8.9 m (battery). The GUI estimate is more pessimistic (≈ 6.6 m minimum) because it uses delayed, extrapolated data.
The configured minimum separation is 4 m; forced slot-swap avoidance tests in `test/test_avoidance.cpp` and in SITL
stayed ≥ 5 m (Gazebo truth).

## Visual summary of reported SITL runs

The figures below replot the single-run results reported above. They are not new SITL runs
and were not independently checked against the original raw flight logs. Network impairments
were injected on the receiver side on localhost; they are not measurements of a physical radio link.
Bounds (≥ or ≤) are preserved as reported, not plotted as exact per-condition measurements.

### Network delay

![Maximum slot error versus injected message delay](experiments/01_network_delay.png)

For the 0.5, 1 and 2 s delay runs, the reported maximum slot errors were 1.5, 2.9 and 3.9 m.
Minimum separation across those tested conditions was ≥ 8.8 m.

For packet loss at 30%, 60% and 90%, only combined bounds are available:
maximum slot error ≤ 1.7 m and minimum separation ≥ 9.0 m. No separate numerical result
for each loss rate is available, so no per-rate curve is shown.

### Simulated GNSS clock correction

![Reported slot error and minimum separation with and without clock correction](experiments/02_clock_sync.png)

### Network partition

![Reported minimum separation in the initial 2|2 partition run and the quorum-gated run](experiments/03_partition_quorum.png)

### Reported minimum separation across fault scenarios

![Reported minimum distances in the fault and forced-swap experiments](experiments/04_sitl_separation.png)

The configured 4 m separation line is a reference threshold, not a formal safety guarantee.
Sampling can miss short-lived minima.

The [summary CSV](experiments/sitl_summary.csv) and [plot script](experiments/plot_graphs.py)
are included for reproducibility of the figures. Separately, see
[standalone core-model checks](experiments/README.md) for simulated follower convergence and planned
slot-path clearance; those two figures are **not** PX4 SITL flight results.

## A bug the partition experiment found

In the first 2\|2 split run each half released the other half's slots after 30 s of silence and recomputed a
two-drone table; both tables used the same slot positions, so the two halves flew into each other
(Gazebo minimum separation 0.24 m). Fix: table-changing decisions require a **quorum** — a drone counts the
table members it can hear (itself included); without a strict majority its link quality is "none", so it flies
to its own altitude layer and does not propose tables. Equal splits therefore make everybody safe-but-passive.
Cost: if half or more of the table members die, the rest eventually return home.

Network impairment is simulated on the receiving side of `/swarm/*` (parameters `test_link_delay`,
`test_link_loss`, `test_link_block`; own messages are never impaired), so no root access is needed.

## Known issues seen while testing

* If the machine's network interface goes down mid-run, DDS discovery breaks and PX4 position data stops
  (seen a few times in long sessions). PX4 data missing for more than 10 s counts as GPS failure and lands the drones.
* After a long Zenoh bridge freeze the link takes several seconds to recover; the "degraded for" threshold
  (60 s) was chosen with that in mind.
* Failsafe thresholds/rewards are hand-chosen; GPS failure and "no position from PX4" are not distinguished.
