# Shared clock (GNSS time)

The virtual leader is `VL = f(mission, t − t0)`, so a clock error of `δ` seconds moves a drone's slot by about
`speed · δ` metres (10 m/s and 0.5 s → 5 m). All drones therefore need a common time base.

## What is implemented

`swarm::SwarmClock` (`include/swarm/swarm_clock.hpp`) is used by `virtual_leader`, `vl_fusion` and
`formation_follower`, so the three nodes of a drone always agree. With `gps_time:=true` it

1. subscribes to PX4's `/fmu/out/vehicle_gnss` (`receiver.time_utc_usec`, accepted only with fix type ≥ 3),
2. computes `offset = utc − local_receive_time` for every sample,
3. keeps a 20 s window and uses its **maximum** (network/driver latency is never negative, so the
   least-delayed sample is closest to the truth; samples more than 0.1 s above the median are rejected as glitches),
4. applies the offset to the local clock: small corrections slew at ≤ 20 ms/s (the virtual leader does not jump),
   corrections above 0.5 s are applied at once, and a clock jump (5 consecutive samples far from the estimate)
   discards the old window,
5. reports `clock_synced = locked` (a valid sample within the last 60 s) in every `VlState`, replacing the manual flag.

If the GNSS time disappears the last offset is kept (holdover) and `locked` turns false after 60 s, so fusion
down-weights that drone. Messages to PX4 keep the raw system clock timestamp, because PX4's own XRCE time
synchronisation expects it.

Default is `gps_time:=false` (plain system clock), which is what you want when the computers are disciplined
by chrony/NTP/PTP.

## Simulation

Gazebo SITL reports `time_utc_usec = 0`, so there is no GNSS time to read. `sim_gnss_time.py` publishes the host's
UTC on the same topic (with a 20 ms artificial receiver delay) so that the estimator can be exercised:

```bash
GPS_TIME=1 ros2 run swarm sitl_swarm.sh                   # drones with gps_time:=true + fake GNSS time
ros2 run swarm scenario.py clock --gps-time               # clock shifted on drone 3: +0.3 s, then -1.5 s, then back
ros2 run swarm scenario.py clock                          # same without the estimator (control)
```

`test_clock_offset` (seconds) shifts one node's local clock; the scenario sets it on all three nodes of drone 3.

## Result (SITL, 4 drones)

| Drone 3 clock | slot error | min. separation (Gazebo) |
|---|---|---|
| −1.5 s, no correction | 8.1 m | 5.4 m |
| −1.5 s, `gps_time` on | 1.4 m | 9.2 m |

The estimator found `+1.480 s` (the 20 ms remainder is the artificial receiver delay, common to all drones and
therefore harmless). A +0.3 s error was removed by slewing in ~10 s.

## Not tested

* Real GNSS time: its accuracy, receiver output delay, leap seconds and behaviour at fix loss must be checked on
  hardware. The 20 ms delay is the same for all drones using the same receiver model and cancels out; different
  receivers would leave a constant bias between drones.
* The ground station clock: `teleop_gcs.py` stamps its references with the GCS system clock, which must be
  synchronised too (chrony/GNSS) for the drones' age check to be meaningful.
* `t0` handed out by scripts is still the host's system time (`date +%s`).
