# Docker

The `Dockerfile` in the repository root is a **recipe**, not a prebuilt image: it downloads and builds every
dependency itself, so nothing large is stored in the repository and the versions are visible.

> Status: built and run once on the author's machine (Ubuntu host, 2026-12-07): 64/64 unit tests pass inside the image,
> 4 drones take off, fly the formation and switch it live, and the web UI is reachable. Not tried on another machine,
> on Windows/macOS, or with a gamepad inside the container.

## Versions used

| Component | Version | Where it is set |
|---|---|---|
| Base image | `ros:jazzy-ros-base` (Ubuntu 24.04, ROS 2 Jazzy) | `Dockerfile` |
| PX4-Autopilot | commit `e1c28e2755` (v1.18 development line) | `install_deps.sh` (`PX4_REF`) |
| px4_msgs | commit `7f7ebd2` (must match PX4) | `install_deps.sh` (`PX4_MSGS_REF`) |
| Micro XRCE-DDS Agent | `v2.4.3` | `install_deps.sh` (`XRCE_REF`) |
| zenoh-bridge-ros2dds | `1.10.2` (x86_64 standalone binary from GitHub releases) | `install_deps.sh` (`ZENOH_VERSION`) |
| Gazebo | Harmonic (`gz sim` 8), installed by PX4's `Tools/setup/ubuntu.sh --no-nuttx` | PX4 |

## Build and run

```bash
docker build -t vl-swarm .            # image is ~9 GB; ~15 min on a 24-core machine with a fast connection
docker run --rm -it -p 127.0.0.1:8080:8080 vl-swarm          # 4 drones, headless, UI on http://localhost:8080
```

* The web UI is published on the loopback interface only; it can send commands to the swarm.
* Gazebo runs headless. To see it you need X11/GPU passthrough (not set up here).
* Gamepad control needs the joystick device in the container (`--device /dev/input/js0`) and `ros2 run joy joy_node`
  plus `teleop_gcs.py` run inside it (`docker exec`), with `ROS_DOMAIN_ID=10`.
* Pass other settings as environment variables, e.g. `-e GPS_TIME=1` (see the header of `sitl_swarm.sh`).
* Stop with Ctrl+C or `docker stop` (the script cleans up its child processes on SIGINT/SIGTERM).

## Without Docker

`./install_deps.sh` runs the same steps on a native Ubuntu 24.04 machine.
