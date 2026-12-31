# Standalone core-model checks and plot reproduction

The four SITL figures (01–04) are visualizations of the reported single-run summary in
[EXPERIMENTS.md](../EXPERIMENTS.md), not fresh simulations or independently audited logs.
[sitl_summary.csv](sitl_summary.csv) transcribes the original reported values and their
comparison operators. Source snapshot: [repository commit 2f3fcc2](https://github.com/y1gitbagcc/px4-virtual-leader-swarm/blob/2f3fcc23f83c8a7f8b85e23ef346c0ec5ae88fa9/docs/EXPERIMENTS.md).

The two additional plots below are separately reproduced **C++ core-model checks** using
the code at the same commit. They are not flight data, and do not constitute a convergence
proof or a guarantee of collision-free flight.

## Follower law: simplified-model convergence

![Slot error versus time using a simplified first-order velocity model](05_follower_convergence.png)

This reproduces the setup of [test_follower.cpp](../../src/swarm/test/test_follower.cpp):
a reference moving at 4 m/s, initial offset (-15, 5, 0) m, a first-order velocity response
with time constant 0.5 s, and a 0.02 s simulation step. The error remains within 2 m
from the sampled time 6.68 s and is approximately 1 m at 59.98 s, consistent with
the configured deadband. The model does not include PX4, aerodynamic dynamics, network
faults, or real-world measurements.

## Planned slot-path geometry

![Minimum pairwise planned slot distance across transitions](06_planned_slot_clearance.png)

Based on the transition setup in [test_formation.cpp](../../src/swarm/test/test_formation.cpp),
four initially line-arranged slots move through square, arrow, line and square configurations
using 12 s quintic transitions. The planned minimum pairwise distance is sampled every
0.05 s. In this specific run the smallest sampled planned distance is approximately 6.25 m.
This is **not** actual vehicle separation; tracking error, communication faults and other
initial configurations are not covered by this check.

## Reproduce

From the repository root, with a C++17 compiler and Python 3 with Matplotlib and NumPy:

```bash
g++ -std=c++17 -O2 -I src/swarm/include \
    src/swarm/src/{follower,formation,membership}.cpp \
    docs/experiments/convergence_probe.cpp -o /tmp/swarm_convergence_probe
/tmp/swarm_convergence_probe docs/experiments
MPLBACKEND=Agg python3 docs/experiments/plot_graphs.py
```

The harness regenerates [follower_convergence.csv](follower_convergence.csv) and
[planned_slot_separation.csv](planned_slot_separation.csv) from the core code. The plotting
script reads those files and the manually transcribed SITL summary CSV and regenerates the
six PNG figures. It does not run PX4 SITL. For original SITL scenario commands, see
[EXPERIMENTS.md](../EXPERIMENTS.md).
